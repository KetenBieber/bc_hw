#pragma once

#ifdef BC_HW_IRQ_TIMING
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
  uint32_t start, completed;
} IrqStamp;

// 在同一 IRQ 入口和出口配对，区间须短于一次 CYCCNT 回绕。
IrqStamp IrqTimingEnter(void);
void IrqTimingExit(IrqStamp stamp);
#ifdef __cplusplus
}
#endif
#define IRQ_TIMING_BEGIN() const IrqStamp irq_stamp = IrqTimingEnter()
#define IRQ_TIMING_END() IrqTimingExit(irq_stamp)
#else
#define IRQ_TIMING_BEGIN() ((void)0)
#define IRQ_TIMING_END() ((void)0)
#endif
