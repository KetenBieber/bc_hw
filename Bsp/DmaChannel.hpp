#pragma once

#include "stm32f1xx.h"
#include "stm32f1xx_ll_dma.h"
#include <cstdint>

// F1 通道号使用 LL_DMA_CHANNEL_x。映射和独占由 App 保证。
struct DmaChannel {
  DMA_TypeDef *dma{};
  std::uint32_t number{};

  bool Valid() const noexcept { return dma && number >= 1 && number <= 7; }

  DMA_Channel_TypeDef *Registers() const noexcept {
    return __LL_DMA_GET_CHANNEL_INSTANCE(dma, number);
  }
  std::uint32_t FlagMask(std::uint32_t flags) const noexcept {
    return flags << (4U * (number - 1U));
  }

  // 每通道四位。只确认本次读到的 HT/TC/TE，避免清除随后到达的事件。
  std::uint32_t TakeFlags() const noexcept {
    const auto shift = 4U * (number - 1U);
    const auto flags = (dma->ISR >> shift) & 0xeU;
    dma->IFCR = flags << shift;
    return flags;
  }
};
