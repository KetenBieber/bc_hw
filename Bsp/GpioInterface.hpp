/**
 * @file GpioInterface.hpp
 * @author Keten (2863861004@qq.com)
 * @brief 为hal库gpio操作封装bsp
 * @version 0.1
 * @date 2026-08-05
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note : 推荐实例化命名要准确表达出output或者input，如gpioa_o_1, gpiob_i_2
 * @versioninfo :
 */
#pragma once
#include "stm32f103xb.h"
#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_cortex.h"
#include "stm32f1xx_hal_exti.h"
#include "stm32f1xx_hal_gpio.h"
#include <algorithm>
#include <cstddef>
#include <stdint.h>

static constexpr uint8_t INVALID_GPIO_PIN_INDEX = 0xFFU;

[[nodiscard]] static constexpr uint8_t
HalGPIOPinToIndex(uint16_t pin) noexcept {
  switch (pin) {
  case GPIO_PIN_0:
    return 0U;
  case GPIO_PIN_1:
    return 1U;
  case GPIO_PIN_2:
    return 2U;
  case GPIO_PIN_3:
    return 3U;
  case GPIO_PIN_4:
    return 4U;
  case GPIO_PIN_5:
    return 5U;
  case GPIO_PIN_6:
    return 6U;
  case GPIO_PIN_7:
    return 7U;
  case GPIO_PIN_8:
    return 8U;
  case GPIO_PIN_9:
    return 9U;
  case GPIO_PIN_10:
    return 10U;
  case GPIO_PIN_11:
    return 11U;
  case GPIO_PIN_12:
    return 12U;
  case GPIO_PIN_13:
    return 13U;
  case GPIO_PIN_14:
    return 14U;
  case GPIO_PIN_15:
    return 15U;
  default:
    return INVALID_GPIO_PIN_INDEX;
  }
}

[[nodiscard]] static uint16_t ToHalGPIOPin(uint16_t pin) { return 1 << pin; }

class GpioInterface {
public:
  using ExtiCallback = void (*)(void);

  enum class gpio_status : uint8_t {
    RESET = 0,
    SET,
  };
  enum class gpio_type : uint8_t {
    Output = 0,
    Input,
  };
  enum class gpio_group : uint8_t { A = 0, B, C, D, E };

  // 注册中断状态
  enum class exti_set_status : uint8_t {
    Ok = 0,        // 注册成功
    EmptyCallback, // 空回调
    LineOccupied,  // exti line重复占用
  };

  // 禁用拷贝构造
  GpioInterface(const GpioInterface &) = delete;
  GpioInterface &operator=(const GpioInterface &) = delete;
  // 禁用移动构造
  GpioInterface(GpioInterface &&) = delete;

  // 注册初始状态
  void Init(gpio_group group, uint16_t pin, gpio_status state, gpio_type type) {
    group_ = group;
    pin_ = pin;
    status_ = state;
    type_ = type;
  }

  // 注册到外部中断管理
  exti_set_status registerEXTI(ExtiCallback callback_func) {
    // 检查回调非空
    if (callback_func == nullptr) {
      return exti_set_status::EmptyCallback;
    }

    // 挂载注册函数
    exti_callback_ = std::move(callback_func);

    if (exti_map[pin_] != nullptr) {
      // 如果已经装了，那么说明重复配置了
      return exti_set_status::LineOccupied;
    }
    // 未占用，直接存
    exti_map[pin_] = this;

    // 最终注册成功
    return exti_set_status::Ok;
  }

  void writePin(gpio_status target_state) noexcept {
    // HAL_GPIO_WritePin(ToHalGPIOGroup(group_), ToHalGPIOPin(pin_),
    //                   ToHalGPIOPinState(target_state));

    // 使用BSRR版本：bit0~15,把对应ODR位置1；bit16~31，把对应ODR位清0;优点是原子写入
    ToHalGPIOGroup(group_)->BSRR = (target_state == gpio_status::RESET)
                                       ? (uint32_t)ToHalGPIOPin(pin_) << 16U
                                       : (uint32_t)ToHalGPIOPin(pin_);
  }

  gpio_status readPin() {
    // 配置为输入模式的io直接调用hal接口读取
    // const auto state =
    //     HAL_GPIO_ReadPin(ToHalGPIOGroup(group_), ToHalGPIOPin(pin_));
    // return HalGPIOPinStateToStatus(state);

    // 直接寄存器版本,读取IDR
    uint32_t mask = 1UL << pin_;

    return ((ToHalGPIOGroup(group_)->IDR & mask) != 0U) ? gpio_status::SET
                                                        : gpio_status::RESET;
  }

private:
  // 返回HAL库GPIO Group
  [[nodiscard]] static GPIO_TypeDef *ToHalGPIOGroup(gpio_group group) {
    switch (group) {
    case gpio_group::A:
      return GPIOA;
    case gpio_group::B:
      return GPIOB;
    case gpio_group::C:
      return GPIOC;
    case gpio_group::D:
      return GPIOD;
    case gpio_group::E:
      return GPIOE;
    default:
      return nullptr;
    }
  }

  [[nodiscard]] static GPIO_PinState ToHalGPIOPinState(gpio_status status) {
    switch (status) {
    case gpio_status::RESET:
      return GPIO_PIN_RESET;
    case gpio_status::SET:
      return GPIO_PIN_SET;
    }
  }

  [[nodiscard]] static gpio_status
  HalGPIOPinStateToStatus(GPIO_PinState state) {
    switch (state) {
    case GPIO_PIN_RESET:
      return gpio_status::RESET;
    case GPIO_PIN_SET:
      return gpio_status::SET;
    }
  }

public:
  // exti中断GpioInterface Map
  inline static GpioInterface *exti_map[16]{nullptr};
  // EXTI回调
  ExtiCallback exti_callback_{};

private:
  gpio_status status_;
  gpio_type type_;
  gpio_group group_;
  uint16_t pin_;
};
