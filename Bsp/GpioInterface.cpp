/**
 * @file GpioInterface.cpp
 * @author Keten (2863861004@qq.com)
 * @brief
 * @version 0.1
 * @date 2026-08-05
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#include "GpioInterface.hpp"
#include <cstddef>

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
  const uint16_t index = HalGPIOPinToIndex(GPIO_Pin);
  if (auto *gpio = GpioInterface::exti_map[index]) {
    if (gpio->exti_callback_ != nullptr && gpio != nullptr) {
      // 检查指针非空，非空再执行
      gpio->exti_callback_();
    }
  }
}