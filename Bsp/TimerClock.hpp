#pragma once
#include "stm32f1xx_ll_rcc.h"
#include <cstdint>

// TimerInterface 和双编码器的触发时钟均使用定时器内核频率。
inline std::uint32_t TimerClockHz(const TIM_TypeDef *tim) noexcept {
  // STM32F103xB: TIM1 uses APB2, TIM2-4 use APB1. A divided APB
  // supplies twice PCLK to its timers.
  const bool advanced = IS_TIM_ADVANCED_INSTANCE(tim);
  const auto pclk =
      advanced
          ? __LL_RCC_CALC_PCLK2_FREQ(SystemCoreClock, LL_RCC_GetAPB2Prescaler())
          : __LL_RCC_CALC_PCLK1_FREQ(SystemCoreClock,
                                     LL_RCC_GetAPB1Prescaler());
  return pclk == SystemCoreClock ? pclk : 2U * pclk;
}
