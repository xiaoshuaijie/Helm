#pragma once

#include <cstring>

#include "FreeRTOS.h"
#include "task.h"
#include "stdio.hpp"

// 在 app_main 将 LibXR::STDIO 绑定到 RTT 0 后启动一次。
class RttTask
{
 public:
  static void Start()
  {
    // 独立使用 AXI SRAM，避免监测任务和快照占用 FreeRTOS 堆或 DTCM。
    alignas(32) static RttTask monitor __attribute__((section(".axi_ram.rtt_monitor")));
    xTaskCreateStatic(Run, "rtt_monitor", kStackWords, &monitor, tskIDLE_PRIORITY + 1,
                      monitor.stack_, &monitor.tcb_);
  }

 private:
  static constexpr UBaseType_t kMaxTasks = 64;
  static constexpr unsigned kStackWords = 512;
  static constexpr TickType_t kPeriod = pdMS_TO_TICKS(1000);

  static void Run(void* arg)
  {
    auto& monitor = *static_cast<RttTask*>(arg);
    TickType_t last_wake = xTaskGetTickCount();
    for (;;)
    {
      xTaskDelayUntil(&last_wake, kPeriod);
      monitor.Report();
    }
  }

  void Report()
  {
    // pcTaskName 指向任务控制块。恢复调度前复制名称，避免任务删除后访问失效指针。
    vTaskSuspendAll();
    const auto count = uxTaskGetSystemState(tasks_, kMaxTasks, nullptr);
    for (UBaseType_t i = 0; i < count; ++i)
    {
      std::memcpy(names_[i], tasks_[i].pcTaskName, configMAX_TASK_NAME_LEN);
    }
    const auto free_heap = xPortGetFreeHeapSize();
    const auto min_heap = xPortGetMinimumEverFreeHeapSize();
    xTaskResumeAll();

    LibXR::STDIO::Printf<"\r\n[FreeRTOS] heap free=%u B min_free=%u B\r\n">(
        static_cast<unsigned>(free_heap), static_cast<unsigned>(min_heap));
    if (count == 0)
    {
      LibXR::STDIO::Printf<"[FreeRTOS] task snapshot exceeds capacity (%u)\r\n">(
          static_cast<unsigned>(kMaxTasks));
      return;
    }

    LibXR::STDIO::Printf<"[FreeRTOS] tasks=%u  stack HWM (min free)\r\n">(
        static_cast<unsigned>(count));
    for (UBaseType_t i = 0; i < count; ++i)
    {
      const auto& task = tasks_[i];
      const auto bytes = task.usStackHighWaterMark * sizeof(StackType_t);
      LibXR::STDIO::Printf<"  #%u %s  %u B\r\n">(static_cast<unsigned>(task.xTaskNumber),
                                                 names_[i], static_cast<unsigned>(bytes));
      // 给调试器留出读取 RTT 上行缓冲区的时间。
      vTaskDelay(1);
    }
  }

  StackType_t stack_[kStackWords];
  StaticTask_t tcb_;
  TaskStatus_t tasks_[kMaxTasks];
  char names_[kMaxTasks][configMAX_TASK_NAME_LEN];
};
