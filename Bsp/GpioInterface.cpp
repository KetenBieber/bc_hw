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

namespace {
bool SinglePin(std::uint16_t mask) { return mask && !(mask & (mask - 1U)); }
unsigned Index(std::uint16_t mask) { return __builtin_ctz(mask); }
unsigned PortIndex(GPIO_TypeDef *port) {
  if (port == GPIOA)
    return 0;
  if (port == GPIOB)
    return 1;
  if (port == GPIOC)
    return 2;
  if (port == GPIOD)
    return 3;
  if (port == GPIOE)
    return 4;
  return 5;
}
} // namespace

BspStatus GpioInterface::Init() noexcept {
  if (initialized_)
    return BspStatus::Ok;
  const auto index = PortIndex(config_.port);
  if (index >= 5 || !SinglePin(config_.mask) ||
      (config_.mode != Mode::Input && config_.mode != Mode::Output))
    return BspStatus::InvalidArgument;
  if (owned_[index] & config_.mask)
    return BspStatus::ResourceConflict;
  owned_[index] |= config_.mask;
  initialized_ = true;
  return BspStatus::Ok;
}

void GpioInterface::DeInit() noexcept {
  if (!initialized_)
    return;
  UnregisterExti();
  owned_[PortIndex(config_.port)] &= ~config_.mask;
  initialized_ = false;
}

BspStatus GpioInterface::Write(bool high) noexcept {
  if (!initialized_)
    return BspStatus::NotInitialized;
  if (!IsOutput())
    return BspStatus::InvalidConfiguration;
  config_.port->BSRR =
      high ? config_.mask : static_cast<std::uint32_t>(config_.mask) << 16U;
  return BspStatus::Ok;
}

BspStatus GpioInterface::Read(bool &high) const noexcept {
  if (!initialized_)
    return BspStatus::NotInitialized;
  high = (config_.port->IDR & config_.mask) != 0;
  return BspStatus::Ok;
}

BspStatus GpioInterface::RegisterExti(Callback callback) noexcept {
  if (!initialized_)
    return BspStatus::NotInitialized;
  if (!callback)
    return BspStatus::InvalidArgument;
  if (IsOutput())
    return BspStatus::InvalidConfiguration;
  auto &slot = lines_[Index(config_.mask)];
  const auto saved = __get_PRIMASK();
  __disable_irq();
  const bool occupied = slot != nullptr;
  if (!occupied) {
    callback_ = callback;
    slot = this;
  }
  __set_PRIMASK(saved);
  return occupied ? BspStatus::ResourceConflict : BspStatus::Ok;
}

void GpioInterface::UnregisterExti() noexcept {
  if (!initialized_)
    return;
  const auto saved = __get_PRIMASK();
  __disable_irq();
  auto &slot = lines_[Index(config_.mask)];
  if (slot == this)
    slot = nullptr;
  callback_ = nullptr;
  __set_PRIMASK(saved);
}

void GpioInterface::Dispatch(std::uint16_t mask) noexcept {
  if (!SinglePin(mask))
    return;
  auto *owner = lines_[Index(mask)];
  if (owner && owner->callback_)
    owner->callback_();
}

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t pin) {
  GpioInterface::Dispatch(pin);
}
