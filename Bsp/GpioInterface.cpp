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
} // namespace

BspStatus GpioInterface::Init() noexcept {
  if (initialized_)
    return BspStatus::Ok;
  if (!IS_GPIO_ALL_INSTANCE(config_.port) || !SinglePin(config_.mask) ||
      (config_.mode != Mode::Input && config_.mode != Mode::Output))
    return BspStatus::InvalidArgument;
  initialized_ = true;
  return BspStatus::Ok;
}

void GpioInterface::DeInit() noexcept {
  if (!initialized_)
    return;
  UnregisterExti();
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
  if (callback_.load(std::memory_order_relaxed))
    return BspStatus::Busy;
  callback_.store(callback, std::memory_order_release);
  return BspStatus::Ok;
}

void GpioInterface::UnregisterExti() noexcept {
  callback_.store(nullptr, std::memory_order_release);
}

void GpioInterface::OnInterrupt() noexcept {
  if (const auto callback = callback_.load(std::memory_order_acquire))
    callback();
}
