# helm 的 RTT Terminal 移植计划

**当前采用 bsp-dev-mc02 的终端绑定方式。RTT 通道 0 绑定 STDIO，LibXR Timer 每 1 ms 调用 PollTask，终端线程独立执行命令。保留 `PlatformInit(..., 4096)`。** 这样即使 `bmi088 show` 在命令里休眠，LibXR 的温控定时任务也能继续调度。

工程基线为 `ca8772d`，板卡为 STM32H723VG，系统为 FreeRTOS。当前工程已完成移植，保留 LibXR v2.0.1 的外设驱动和 RamFS，尚未烧录或测量运行时栈余量。下文保留移植前的分析和隔离试验记录。

## 当前工程的构建与复现

应用侧已经集成 RTT。当前工作区已应用[子模块回移补丁](../patches/libxr-v2.0.1-rtt.patch)，无需重复应用。补丁包含与回移代码匹配的 Terminal、STDIO 测试，目录遍历预期按 v2.0.1 RamFS 的字典序调整。

新检出工程并初始化子模块后，若 LibXR 是干净的 `5161373d`，从工程根目录依次执行以下命令，检查失败时停止。之后按第 5 节从 `libxr gen` 开始构建，跳过试验包的两份补丁。

```powershell
git -C Middlewares/Third_Party/LibXR apply --check ../../../patches/libxr-v2.0.1-rtt.patch
git -C Middlewares/Third_Party/LibXR apply ../../../patches/libxr-v2.0.1-rtt.patch
```

| 工程构建 | Flash | DTCMRAM | `_SEGGER_RTT` | 上行环 | 下行环 |
| --- | ---: | ---: | --- | --- | --- |
| Debug | 196436 B | 119640 / 131072 B | `0x2001C760` | `0x2001C360` | `0x2001C2E0` |
| Release | 153500 B | 119576 / 131072 B | `0x2001C720` | `0x2001C320` | `0x2001C2A0` |

## 1. 移植前的命令为什么受 4096 影响

| 位置 | 移植前的行为 |
| --- | --- |
| [User/app_main.cpp 第 85 行](../User/app_main.cpp#L85) | `PlatformInit` 设置 LibXR 软件定时器线程的优先级和栈大小。 |
| [libxr_system.cpp](../Middlewares/Third_Party/LibXR/system/freertos/libxr_system.cpp#L23)、[timer.cpp](../Middlewares/Third_Party/LibXR/src/system/timer.cpp#L29)、[thread.hpp](../Middlewares/Third_Party/LibXR/system/freertos/thread.hpp#L88) | 首次 `Timer::Add` 创建 `libxr_timer_task`。传入 4096 字节，在本端口对应 1024 个 32 位栈单元。 |
| [User/app_main.cpp 第 152–159 行](../User/app_main.cpp#L152) | USB CDC 绑定到 `STDIO`，每 10 ms 在同一个 Timer 线程调用 `terminal.TaskFun`。 |
| [driver.hpp](../Middlewares/Third_Party/LibXR/src/middleware/terminal/driver.hpp#L45)、[command.hpp](../Middlewares/Third_Party/LibXR/src/middleware/terminal/command.hpp#L227) | `TaskFun → Parse → ExecuteCommand → File::Run` 同步执行。参数解析、命令回调及其中的浮点打印都消耗调用者的栈。 |
| [BMI088.hpp](../Modules/xrobot-org/BMI088/BMI088.hpp#L393)、[TiltAHRS.hpp](../Modules/xrobot-org/TiltAHRS/TiltAHRS.hpp#L1083) | BMI088 的温控任务每 50 ms 运行。两模块的 `show` 以及 BMI088 的 `cali` 都有循环休眠，当前会推迟同线程的其他 Timer 回调。 |

这解释了栈大小和命令行为的关联。是否已经溢出，还需要水位、故障现场或溢出钩子记录。还有两项容易混淆的配置。

- [User/libxr_config.yaml](../User/libxr_config.yaml#L6) 中 `software_timer.stack_depth` 原为 1024，已同步为 4096，避免 libxr 6.0.1 重新生成时缩栈。
- [Core/Src/freertos.c](../Core/Src/freertos.c#L54) 的 `defaultTask` 有独立的 16384 字节栈。`configTIMER_TASK_STACK_DEPTH` 属于 FreeRTOS 原生定时器任务，二者都不控制 `libxr_timer_task`。

## 2. 选定执行方式

| 方案 | 命令执行栈 | 仍依赖 LibXR Timer 的部分 |
| --- | --- | --- |
| 仅把 CDC 端口换成 RTT，继续用 Timer 调度 `TaskFun` | Timer | 全部命令，且还要安排 RTT 轮询 |
| **当前方案**，Shell 独立线程，Timer 执行 `RttUart::PollTask` | Shell | RTT 接收和需要轮询的发送，Timer 卡住时输入会停 |
| 原隔离试验方案，Shell 和 RTT 轮询各自独立 | Shell | 温控等原有定时业务，收发和命令执行均移出 Timer |

| 线程 | 初始栈 | 优先级 | 工作 |
| --- | ---: | --- | --- |
| `libxr_timer_task` | 4096 B | MEDIUM | 每 1 ms 轮询 RTT，每 50 ms 执行 BMI088 温控 |
| `terminal` | 2048 B | MEDIUM | `Terminal::ThreadFun` 阻塞等待读端口，串行处理命令 |

SWD 写入内存不会产生 UART 中断。阻塞读等数据时必须有其他执行上下文推进轮询。长命令仍会占用 Shell，后续命令需等它返回。发送日志的其他任务也会使用各自的栈。上述数字是试验起点，不能据此保证最小可用栈。

## 3. 固定依赖，保留现有板级驱动

核对时 [PR #444](https://github.com/xrobot-org/libxr/pull/444) 与 [feat/segger-rtt 的提交](https://github.com/xrobot-org/libxr/tree/be58af39b049918ace9a72600d397a8823f8754f) 都指向 `be58af39`。PR 以 `dev` 为基线。本工程固定在 v2.0.1 的 `5161373d`，与该分支相差 553 个文件。

直接替换依赖的两次试编译均失败。保留 CDC 时缺少生成器引用的 `stm32_usb_dev.hpp`，禁用 CDC 后 [xrobot.lock](../xrobot.lock) 固定的 BMI088 `e4e64d70` 在第 212、234、261 行调用了新版 SPI 已移除的 `MemWrite/MemRead`。单改 USB 头文件无法解决整组问题。

**推荐在 v2.0.1 上回移以下内容**，保留当前 STM32、SPI、USB、RamFS 和 BMI088 版本。隔离验证采用了这组变更。

1. 取 [RTT 驱动目录](https://github.com/xrobot-org/libxr/tree/be58af39b049918ace9a72600d397a8823f8754f/src/driver/debug) 的 `rtt_uart.{cpp,hpp}`、`segger_rtt.{cpp,hpp}`、`segger_rtt_lock.hpp` 和 `segger_rtt_print.hpp`，保留版权和许可声明。补入 `src/core/libxr_def.hpp` 中各编译器的 `LIBXR_ALWAYS_INLINE` 宏。
2. 同步该提交的 `src/core/rw/stdio.{cpp,hpp}` 和 `src/middleware/terminal/` 下五个头文件，包含 [PR #435](https://github.com/xrobot-org/libxr/pull/435) 的写锁和流绑定处理。仅对 `write_port.hpp`、`write_stream.cpp` 应用 [延迟获取写端口的改动](https://github.com/xrobot-org/libxr/commit/4a7a5500)。保留旧版队列的空指针检查。
3. 在子模块 CMake 为 `xr` 添加两个 RTT 源文件，公开一致的缓冲区和缓存宏。工程根 CMake 在引入 `cmake/LibXR.CMake` 前设置 `LIBXR_RTT_ENABLE=ON`、`LIBXR_RTT_UP0_BUFFER_SIZE=1024`、`LIBXR_RTT_DOWN0_BUFFER_SIZE=128`、`LIBXR_RTT_ENABLE_CACHE_OPS=OFF`。最后一项以控制块和环都在非缓存区为前提。
4. 正式集成时保存可复现的子模块补丁或固定可获取的回移提交。仅提交父仓库里的应用改动会导致其他人缺少 RTT 源码。将来整体升级 LibXR 时再一并迁移生成器和 BMI088，移除重复的回移代码。

## 4. 改动应用入口

1. 在 `User/libxr_config.yaml` 设置 `terminal_source: ""` 和 `software_timer.stack_depth: 4096`。保留 USB 实例，停止自动生成 CDC Terminal。libxr 6.0.1 只识别已登记的 UART，不能直接填 `rtt_uart`。来源为空时生成器也不创建 RamFS，`Terminal.run_as_thread` 不生效，线程由下面的用户代码创建。
2. [用户区 1](../User/app_main.cpp#L24) 引入 `debug/rtt_uart.hpp`，保留加热器和舵向 CAN 的头文件。
3. [用户区 3](../User/app_main.cpp#L207) 构造 `rtt0`，使用 `DROP_ON_FULL` 和 `DEFER_TO_POLL`。将 `RttUart::PollTask` 注册为 1 ms 的 Timer 任务，随后绑定 STDIO 并创建唯一的 RamFS 和 Terminal。注册 `rtt0`、`ramfs` 和 `terminal`，保留加热器和舵向 CAN。线程设置以用户区代码为准。
4. 继续让 CDC 作为普通 UART 注册，命令和 LibXR 全局 STDIO 改用 RTT。此方案仍执行 USB 外设初始化，若目标还包括消除 USB 初始化失败对启动的影响，另行在 YAML 禁用 USB 并同步 CubeMX 的 PCD、时钟和中断配置，检查 [main.c](../Core/Src/main.c#L131)。仅拔线验证不了这一点。

## 5. 复现和构建检查

以下两份补丁只用于复现旧的隔离试验，会创建独立轮询线程。当前工程请跳过所有 `git apply` 行。若采用补丁，跳过上文手工修改步骤。以下 PowerShell 命令假设已将补丁放在工程根目录下的 `build/RTT-444`，先在干净的试验分支逐条执行，任何一步失败即停止。前两条检查不会写入源码。

```powershell
git -C Middlewares/Third_Party/LibXR apply --check ../../../build/RTT-444/01-libxr-v2.0.1.patch
git apply --check build/RTT-444/02-helm.patch
git -C Middlewares/Third_Party/LibXR apply ../../../build/RTT-444/01-libxr-v2.0.1.patch
git apply build/RTT-444/02-helm.patch
libxr gen -i .config.yaml -o User/app_main.cpp --xrobot
xrobot gen -c User/xrobot.yaml
cmake --preset Debug
cmake --build --preset Debug --parallel 8
cmake --preset Release
cmake --build --preset Release --parallel 8
arm-none-eabi-nm -S -C build/Debug/CtrBoard-H7_ALL.elf | Select-String '_SEGGER_RTT$|g_(up|down)0_buffer'
```

在隔离副本上运行 libxr 6.0.1 和 xrobot 1.0.1，再生成时用户区保持不变。Debug 和 Release 均已交叉编译、链接，并检查 ELF 符号。编译时出现的 SPI6 单向 DMA 提示与本次 RTT 无关。

| 试验构建 | Flash | DTCMRAM | 控制块 | 上行环 | 下行环 |
| --- | ---: | ---: | --- | --- | --- |
| Debug | 195268 B | 119640 / 131072 B | `0x2001C760` | `0x2001C360` | `0x2001C2E0` |
| Release | 153228 B | 119576 / 131072 B | `0x2001C720` | `0x2001C320` | `0x2001C2A0` |

[链接脚本](../STM32H723xG_flash.ld#L217) 将默认 BSS 放在 DTCMRAM。以上三个符号均按 32 字节对齐。[ST AN4838](https://www.st.com/resource/en/application_note/an4838-introduction-to-memory-protection-unit-management-on-stm32-mcus-stmicroelectronics.pdf#page=9) 说明 M7 的 TCM 不走 D-Cache。保留全局 D-Cache，每次链接后复核地址。若探针不能稳定访问 DTCM，改用探针可访问、经 MPU 显式配置为非缓存的专用 SRAM 区，重新验证双向读写。

## 6. 上板验收与栈调整

1. **验证链路。** 独立供电，拔掉板载 USB 数据线，使用支持 RTT 的 SWD 探针。可从 J-Link、SWD 4 MHz、CH0 开始，按 [SEGGER RTT 说明](https://kb.segger.com/RTT) 连接。自动搜索失败时指定当前 ELF 中的 `_SEGGER_RTT` 地址，或搜索 `0x20000000` 起的 128 KiB。地址随构建变化。主机分段发送时按实际写入量续传，128 B 下行环最多容纳 127 B。
2. **验证命令。** 等待模块初始化，按回车确认出现 `XRobot:/$` 提示符，再执行 `ls`、`bmi088 list_offset`、`bmi088 show 1000 50`、`ahrs show 1000 100`。正常读出时两条 show 分别应有 20、10 行数据。发送 `ls\rls\n` 应执行两次，单个 CRLF 只执行一次。输入 `ahrs show 100 10 x y` 应整条拒绝并提示 `Too many arguments.`，5 个参数含命令名。避免用会写入校准数据的 `bmi088 cali` 做常规冒烟测试。
3. **验证调度。** 在命令回调和温控回调记录当前任务名与时间戳。执行 `ahrs show 10000 10`，命令应在 `terminal`，RTT 轮询和温控应在 `libxr_timer_task`。对比空闲时的 50 ms 周期分布，确认没有与命令等长的停顿。不要用长时间断点测周期。
4. **验证断连。** 默认 `DROP_ON_FULL` 在上行空间不足时允许丢整次写请求。停读、重新连接并再执行 `ls`，确认业务仍运行且终端能恢复。记录 `GetTxDroppedBytes()`、`GetTxDroppedRequests()` 和 `terminal.GetDroppedOutputBytes()` 的增量。前两项表示 RTT 上行丢弃，后一项只反映 Terminal 自身未入队的输出。正常速率下预期无新增丢弃。
5. **测量内存。** [FreeRTOSConfig.h](../Core/Inc/FreeRTOSConfig.h#L74) 配置了 100352 B 的 heap_4、水位查询和二级栈检查，但 [溢出钩子](../Core/Src/freertos.c#L70) 当前为空。测试固件应在钩子中保存故障任务句柄、停在调试断点，避免在故障栈打印。用任务跟踪或 `uxTaskGetSystemState` 采集各线程历史最小剩余栈，也可用 `uxTaskGetStackHighWaterMark(handle) * sizeof(StackType_t)` 换算为字节。同步记录 `xPortGetFreeHeapSize()` 和 `xPortGetMinimumEverFreeHeapSize()`。新增的终端线程栈为 2048 B，还需任务控制块、端口队列、信号量等。链接表的 DTCM 剩余空间不能代表运行时堆余量。
6. **最后才缩栈。** 分别在 Debug 和 Release 记录冷启动、全模块运行、长命令、断连重连后的最低余量。优先保持所有线程有明确余量且没有溢出记录。若 Timer 实测允许，单独将 YAML 中的 4096 调至 3072，重新生成并复测，再评估 2048。可用剩余至少 25% 且至少 512 B 作为首轮工程目标，最终按最坏路径确定。若出现异常先恢复上次通过的配置，不能直接认定 1024 安全。

**回退。** 若仅应用了配套补丁且未作后续修改，先对主工程补丁、再对子模块补丁分别执行 `git apply -R --check` 和 `git apply -R`，在各自仓库运行。恢复 CDC 后运行 `xrobot gen -c User/xrobot.yaml` 并重新构建。原 YAML 仍写着 1024，若要再运行 `libxr gen`，先将其与 4096 对齐。若已经提交移植，成对回退应用改动和子模块版本。
