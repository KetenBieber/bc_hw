/**
 * @file TimerInterface.cpp
 * @author Keten (2863861004@qq.com)
 * @brief
 * @version 0.1
 * @date 2026-08-06
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#include "TimerInterface.hpp"

#include "TimUpdateRouter.hpp"

namespace {

[[nodiscard]] BspStatus FromHalStatus(HAL_StatusTypeDef status) noexcept {
  switch (status) {
  case HAL_OK:
    return BspStatus::Ok;
  case HAL_BUSY:
    return BspStatus::Busy;
  case HAL_TIMEOUT:
    return BspStatus::Timeout;
  case HAL_ERROR:
  default:
    return BspStatus::HardwareError;
  }
}

} // namespace

TimerInterface::TimerInterface(TIM_HandleTypeDef *htim, UpdateCallback callback,
                               void *context) noexcept
    : htim_(htim), callback_(callback), callback_context_(context) {}

BspStatus TimerInterface::Init() noexcept {
  if ((htim_ == nullptr) || (htim_->Instance == nullptr)) {
    return BspStatus::InvalidArgument;
  }

  if (!TimUpdateRouter::Bind(htim_, this, &TimerInterface::RouteUpdate)) {
    return BspStatus::ResourceConflict;
  }

  initialized_ = true;
  return BspStatus::Ok;
}

BspStatus TimerInterface::Start() noexcept {
  if (!initialized_) {
    return BspStatus::NotInitialized;
  }

  if (started_) {
    return BspStatus::Ok;
  }

  __HAL_TIM_CLEAR_FLAG(htim_, TIM_FLAG_UPDATE);
  const HAL_StatusTypeDef status = HAL_TIM_Base_Start_IT(htim_);

  if (status == HAL_OK) {
    started_ = true;
  }

  return FromHalStatus(status);
}

BspStatus TimerInterface::Stop() noexcept {
  if (!initialized_) {
    return BspStatus::NotInitialized;
  }

  if (!started_) {
    return BspStatus::Ok;
  }

  const HAL_StatusTypeDef status = HAL_TIM_Base_Stop_IT(htim_);

  if (status == HAL_OK) {
    started_ = false;
  }

  return FromHalStatus(status);
}

std::uint32_t TimerInterface::GetRawCount() const noexcept {
  return (htim_ != nullptr)
             ? static_cast<std::uint32_t>(__HAL_TIM_GET_COUNTER(htim_))
             : 0U;
}

std::uint64_t TimerInterface::GetPeriodTicks() const noexcept {
  return (htim_ != nullptr)
             ? static_cast<std::uint64_t>(__HAL_TIM_GET_AUTORELOAD(htim_)) +
                   1ULL
             : 0ULL;
}

// 设计两层回调是为了让Router面对统一形式的RouteUpdate回调
// 而要执行用户的回调函数，通常需要传入用户的上下文（其实就是类本身this）
// 而这个上下文通常是只有用户类才能知道并且进行转换得到的，所以把这个给到Router实现不太现实

void TimerInterface::RouteUpdate(void *context) noexcept {
  static_cast<TimerInterface *>(context)->OnUpdateInterrupt();
}

void TimerInterface::OnUpdateInterrupt() noexcept {
  if (callback_ != nullptr) {
    callback_(callback_context_);
  }
}
