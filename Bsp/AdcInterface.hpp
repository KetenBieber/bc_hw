#pragma once
#include "BspStatus.hpp"
#include "SystemTick.h"
#include "stm32f1xx_ll_adc.h"
#include <cstdint>

// 前台单一所有者。MX_ADC1_Init 配置连续单通道，Init 校准并启动一次。
// Poll 非阻塞读取最新完成值，未读期间的历史转换会被覆盖。
class AdcInterface final {
public:
  explicit AdcInterface(ADC_TypeDef *adc) noexcept : adc_(adc) {}
  AdcInterface(const AdcInterface &) = delete;
  AdcInterface &operator=(const AdcInterface &) = delete;
  [[nodiscard]] BspStatus Init() noexcept {
    if (ready_)
      return BspStatus::Ok;
    if (!adc_)
      return BspStatus::InvalidArgument;

    // F1 校准前需关闭至少两个 ADC 周期，上电后再等待稳定。
    if (__get_PRIMASK())
      return BspStatus::Busy;
    LL_ADC_Disable(adc_);
    WaitForStability();
    LL_ADC_Enable(adc_);
    WaitForStability();
    adc_->CR2 |= ADC_CR2_RSTCAL;
    if (!WaitClear(ADC_CR2_RSTCAL))
      return BspStatus::Timeout;
    LL_ADC_StartCalibration(adc_);
    if (!WaitClear(ADC_CR2_CAL))
      return BspStatus::Timeout;
    LL_ADC_REG_StartConversionSWStart(adc_);
    ready_ = true;
    return BspStatus::Ok;
  }
  [[nodiscard]] bool Poll(std::uint16_t &code) noexcept {
    if (!ready_ || !LL_ADC_IsActiveFlag_EOS(adc_))
      return false;
    code = static_cast<std::uint16_t>(LL_ADC_REG_ReadConversionData12(adc_));
    return true;
  }

private:
  static void WaitForStability() noexcept {
    // 至少 1 us，覆盖当前 12 MHz ADC 的两个时钟周期。
    for (auto n = SystemCoreClock / 1000000U + 1U; n; --n)
      __NOP();
  }

  bool WaitClear(std::uint32_t bit) const noexcept {
    const auto start = GetMilliseconds();
    // 沿用 10 ms 校准期限。即使 SysTick 停滞，轮询次数也有上界。
    constexpr unsigned timeout_ms = 10;
    auto budget = SystemCoreClock / 1000U * timeout_ms;
    while (adc_->CR2 & bit) {
      if (!budget-- || GetMilliseconds() - start >= timeout_ms)
        return false;
    }
    return true;
  }

  ADC_TypeDef *adc_;
  bool ready_{};
};
