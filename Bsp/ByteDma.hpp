#pragma once
#include "DmaChannel.hpp"

// UART 和 I²C 共用的字节传输。MX 配置模式，装载时只改本次地址、长度和中断。
namespace ByteDma {
inline bool Configured(DmaChannel channel, std::uint32_t mode) noexcept {
  constexpr auto mask = DMA_CCR_MEM2MEM | DMA_CCR_MSIZE | DMA_CCR_PSIZE |
                        DMA_CCR_MINC | DMA_CCR_PINC | DMA_CCR_DIR |
                        DMA_CCR_CIRC;
  return channel.Valid() &&
         (channel.Registers()->CCR & mask) == (DMA_CCR_MINC | mode);
}

inline void Stop(DmaChannel channel) noexcept {
  auto *regs = channel.Registers();
  regs->CCR &= ~DMA_CCR_EN;
  regs->CCR &= ~(DMA_CCR_TCIE | DMA_CCR_TEIE | DMA_CCR_HTIE);
  channel.dma->IFCR = channel.FlagMask(DMA_IFCR_CGIF1);
}

inline void Start(DmaChannel channel, volatile std::uint32_t &dr,
                  const void *data, std::uint16_t length,
                  bool half = false) noexcept {
  Stop(channel);
  auto *regs = channel.Registers();
  regs->CPAR = reinterpret_cast<std::uintptr_t>(&dr);
  regs->CMAR = reinterpret_cast<std::uintptr_t>(data);
  regs->CNDTR = length;
  regs->CCR |=
      DMA_CCR_TEIE | DMA_CCR_TCIE | (half ? unsigned(DMA_CCR_HTIE) : 0U);
  __DMB();
  LL_DMA_EnableChannel(channel.dma, channel.number);
}
} // namespace ByteDma
