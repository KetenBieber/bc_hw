#include "InterruptTiming.hpp"
#ifdef BC_HW_IRQ_TIMING
#if BC_HW_SYSTEMVIEW
#include "SEGGER_SYSVIEW.h"
#endif

namespace {
// EXTI 优先级为 0，RTT 默认 BASEPRI 无法屏蔽它。记录事件时也要保护写入。
struct Guard {
  const std::uint32_t saved{__get_PRIMASK()};
  Guard() { __disable_irq(); }
  ~Guard() { __set_PRIMASK(saved); }
};

std::uint32_t clock_hz{}, completed{};

// 同时读取时间和已完成的 IRQ 周期，调用者持有 Guard。
IrqStamp Snapshot() noexcept { return {DWT->CYCCNT, completed}; }
} // namespace

BspStatus InterruptTiming::Start(const DWTInterface &clock,
                                 void (*describe)()) noexcept {
  if (!clock.IsInitialized())
    return BspStatus::NotInitialized;
  const auto hz = clock.FrequencyHz();
  if (clock_hz)
    return clock_hz == hz ? BspStatus::Ok : BspStatus::ResourceConflict;
#if BC_HW_SYSTEMVIEW
  SEGGER_SYSVIEW_Init(hz, hz, nullptr, describe);
#else
  (void)describe;
#endif
  Guard lock;
  clock_hz = hz;
  return BspStatus::Ok;
}

extern "C" IrqStamp IrqTimingEnter(void) {
  Guard lock;
  if (!clock_hz)
    return {};
  const auto stamp = Snapshot();
#if BC_HW_SYSTEMVIEW
  SEGGER_SYSVIEW_RecordEnterISR();
#endif
  return stamp;
}

extern "C" void IrqTimingExit(IrqStamp stamp) {
  Guard lock;
  if (!clock_hz)
    return;
#if BC_HW_SYSTEMVIEW
  SEGGER_SYSVIEW_RecordExitISR();
#endif
  // 用进入前的累计值加整个外层区间，覆盖已入账的子区间，避免重复。
  completed = stamp.completed + (DWT->CYCCNT - stamp.start);
}

InterruptTiming::InterruptTiming(TaskTiming &report, unsigned marker) noexcept
    : report_(report) {
  Guard lock;
#if BC_HW_SYSTEMVIEW
  marker_ = marker;
  if (marker_ && clock_hz)
    SEGGER_SYSVIEW_MarkStart(marker_);
#else
  (void)marker;
#endif
  begin_ = Snapshot();
}

InterruptTiming::~InterruptTiming() {
  Guard lock;
  if (!clock_hz)
    return;
  const auto end = Snapshot();
#if BC_HW_SYSTEMVIEW
  if (marker_)
    SEGGER_SYSVIEW_MarkStop(marker_);
#endif
  const auto elapsed = end.start - begin_.start;
  const auto irq = end.completed - begin_.completed;
  const auto execution = elapsed - irq;
  // 同一 report 可被高优先级任务重入，保护整次写回。
  ++report_.runs;
  report_.last_elapsed = elapsed;
  report_.last_irq = irq;
  report_.last_execution = execution;
  report_.elapsed_total += elapsed;
  report_.irq_total += irq;
  if (elapsed > report_.max_elapsed)
    report_.max_elapsed = elapsed;
  if (irq > report_.max_irq)
    report_.max_irq = irq;
  if (execution > report_.max_execution)
    report_.max_execution = execution;
}
#endif
