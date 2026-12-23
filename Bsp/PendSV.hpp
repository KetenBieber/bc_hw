#pragma once
#include "stm32f1xx_hal.h"

// 单核 Cortex-M3。请求可以合并，事件序号由调用者保存。
inline void RequestPendSV() noexcept {
  __DMB();
  SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
}
