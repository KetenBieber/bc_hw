#pragma once

#ifdef BC_HW_IRQ_TIMING
#include "DWTInterface.hpp"
#include "irq_timing.h"

// 单位为内核周期。execution 包含普通子调用，只扣已插桩的抢占区间。
struct TaskTiming {
  std::uint32_t runs{}, last_elapsed{}, last_irq{}, last_execution{};
  std::uint32_t max_elapsed{}, max_irq{}, max_execution{};
  std::uint64_t elapsed_total{}, irq_total{};
};

class InterruptTiming final {
public:
  // 平台初始化后借用运行中的 DWT，同频重复启动不清零。
  // 首次启动时注册可选的 SystemView 描述回调，须可在中断上下文调用。
  [[nodiscard]] static BspStatus Start(const DWTInterface &clock,
                                       void (*describe)() = nullptr) noexcept;

  // Start 成功后可嵌套或重入。report 须覆盖整个作用域，区间小于一次
  // CYCCNT 回绕且不跨休眠。非零 marker 仅在 SystemView 中标出任务。
  explicit InterruptTiming(TaskTiming &report, unsigned marker = 0) noexcept;
  ~InterruptTiming();
  InterruptTiming(const InterruptTiming &) = delete;
  InterruptTiming &operator=(const InterruptTiming &) = delete;

private:
  TaskTiming &report_;
  IrqStamp begin_{};
#if BC_HW_SYSTEMVIEW
  unsigned marker_;
#endif
};
#endif
