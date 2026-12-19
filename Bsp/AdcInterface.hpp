#pragma once
#include "BspStatus.hpp"
#include "adc.h"

// 前台单一所有者。MX_ADC1_Init 配置连续单通道，Init 校准并启动一次。
// Poll 非阻塞读取最新完成值，未读期间的历史转换会被覆盖。
class AdcInterface final {
public:
  explicit AdcInterface(ADC_HandleTypeDef &adc) noexcept : adc_(adc) {}
  AdcInterface(const AdcInterface &) = delete;
  AdcInterface &operator=(const AdcInterface &) = delete;
  [[nodiscard]] BspStatus Init() noexcept {
    if (ready_)
      return BspStatus::Ok;
    if (!adc_.Instance || HAL_ADCEx_Calibration_Start(&adc_) != HAL_OK ||
        HAL_ADC_Start(&adc_) != HAL_OK)
      return BspStatus::HardwareError;
    ready_ = true;
    return BspStatus::Ok;
  }
  [[nodiscard]] bool Poll(std::uint16_t &code) noexcept {
    if (!ready_ || !__HAL_ADC_GET_FLAG(&adc_, ADC_FLAG_EOC))
      return false;
    code = static_cast<std::uint16_t>(HAL_ADC_GetValue(&adc_));
    return true;
  }
private:
  ADC_HandleTypeDef &adc_;
  bool ready_{};
};
