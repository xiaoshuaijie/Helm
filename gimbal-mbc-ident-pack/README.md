# Gimbal MBC 模型与分步动力学辨识参考包

自包含参考包，面向「Yaw / Pitch 分开激励采数 + 离线分步最小二乘拟合」。

## 1. 文件说明

- `GimbalMbc.hpp`：刚体模型 + ESO + 单位双积分器状态反馈控制器（来自 `SCNU-Vanguard/NeckGimbal`）。
- `ident_generator.hpp`：MCU 侧自动激励轨迹生成器（`IdentState` + `StepIdent`，支持慢速三角扫角、多频正弦、多俯仰角 Yaw 梯形往复）。
- `fit_gimbal_mbc.py`：上位机离线分步最小二乘拟合脚本（仅依赖 `numpy` 与 `scipy`，已按 `active` 连续段切分，不会跨停顿微分）。

## 2. 坐标系与上电前检查

1. **标准 FLU 右手系**：Pitch 绕车体 `+Y` 轴，**抬头为负（`pit < 0`）、低头为正（`pit > 0`）**；电机反馈/力矩方向须与 IMU 一致（反向时在电机参数中置 `reverse: true`）。
2. **采数阶段关闭 MBC**：置 `mbc.enable_pit = false`、`mbc.enable_yaw = false`、`pit_lc = 0`，用现有能稳住的串级 PID 位置环直接跟踪 `StepIdent` 输出的 `target_pit` / `target_yaw`。
3. **安全限幅**：`pit_lo` / `pit_hi` 必须留在机械限位内侧 `0.03~0.05 rad`；任意时刻切回 `RELAX` 务必调用 `ident.Reset()`。

## 3. 推荐三组激励方案

1. **重力 + 慢速摩擦（输出 `ident_pitch_sweep.csv`）**
   - `StartPitchSweep(0.08f, 2, pit_lo, pit_hi)`（慢速 2 圈）
   - `StartPitchSweep(0.20f, 3, pit_lo, pit_hi)`（中速 3 圈）
2. **Pitch 惯量与摩擦（输出 `ident_pitch_sine.csv`）**
   - 行程中点（例 `-0.12 rad`）跑 3 个频段：`1.5 Hz / 0.06 rad / 8 周期`、`3.0 Hz / 0.04 rad / 10 周期`、`5.0 Hz / 0.025 rad / 12 周期`
   - 上下各偏移一点（例 `-0.22` 与 `-0.02 rad`）各补一组：`2.5 Hz / 0.04 rad / 8 周期`
3. **Yaw 变惯量与摩擦（输出 `ident_yaw_trap.csv`）**
   - 分别固定在 3~4 个不同 Pitch 角（例 `-0.26, -0.16, -0.06, +0.04 rad`），每组 `StartYawTrap(pit, 2.0f, 10.0f, 2, yaw_now, 0.8f)`

### CSV 表头约定（1 kHz 采样即可）

```csv
t_us,active,pit,yaw,gyro_pit,gyro_yaw,u_pit,u_yaw
```

- `t_us`：微秒时间戳；`active`：处于激励段记 `1`，其余记 `0`
- `pit` / `yaw`：弧度（`rad`）；`gyro_pit` / `gyro_yaw`：角速度（`rad/s`）
- `u_pit` / `u_yaw`：下发给电机的力矩（`N*m`，与 `motor->Control(torque)` 同量纲同符号）

## 4. 离线拟合与带宽整定

```bash
pip install numpy scipy
python fit_gimbal_mbc.py --sweep ident_pitch_sweep.csv --sine ident_pitch_sine.csv --trap ident_yaw_trap.csv
```

### 两个最容易踩的坑

1. **勿把中间有停顿的多段数据当连续序列直接求导**：`fit_gimbal_mbc.py` 会自动按 `active > 0.5` 的连续段分别做 `filtfilt` 和 `np.gradient`；如果自己改写脚本，千万别直接 `np.diff(gyro) / dt`。
2. **先验重力手感再开 `mbc`**：把拟合出的 `pit_lc`、`pit_theta` 填入配置，先保持 `enable_pit = false`、低增益手推 Pitch，全行程应当几乎“失重”（无明显回弹或砸头）；这一步通过后再逐轴开 `enable_pit`、`enable_yaw`。

### 闭环增益速算

模型补偿后两轴等效为单位双积分器 `q_ddot = a`，按目标自然频率 `wn (rad/s)` 与阻尼比 `zeta`（推荐 `0.8`）直接设定：

- `kp = wn^2`，`kd = 2 * zeta * wn`
  - 例：`wn = 18 rad/s, zeta = 0.8` -> `kp = 324.0, kd = 28.8`
  - 例：`wn = 22 rad/s, zeta = 0.8` -> `kp = 484.0, kd = 35.2`
- `wo`（ESO 观测器带宽）：从 `20~25 rad/s` 起步，无陀螺仪高频嗡鸣后再提到 `30~35 rad/s`。
