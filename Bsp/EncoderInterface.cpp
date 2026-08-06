/**
 * @file EncoderInterface.cpp
 * @author Keten (2863861004@qq.com)
 * @brief 编码器接口
 * @version 0.1
 * @date 2026-08-06
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#include "EncoderInterface.hpp"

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

EncoderInstance::EncoderInstance(TIM_HandleTypeDef *htim) noexcept
    : htim_(htim) {}

BspStatus EncoderInstance::Init() noexcept {
  if ((htim_ == nullptr) || (htim_->Instance == nullptr)) {
    return BspStatus::InvalidArgument;
  }

  // MX_TIMx_Init() has completed, so it is now safe to read ARR.
  counter_period_ =
      static_cast<std::uint64_t>(__HAL_TIM_GET_AUTORELOAD(htim_)) + 1ULL;

  if (counter_period_ < 2ULL) {
    return BspStatus::InvalidConfiguration;
  }

  if (!TimUpdateRouter::Bind(htim_, this, &EncoderInstance::RouteUpdate)) {
    return BspStatus::ResourceConflict;
  }

  wrap_count_.store(0, std::memory_order_relaxed);
  zero_offset_ = 0;

  // Establish deterministic runtime state without reconfiguring the timer.
  __HAL_TIM_SET_COUNTER(htim_, 0U);
  __HAL_TIM_CLEAR_FLAG(htim_, TIM_FLAG_UPDATE);

  initialized_ = true;
  return Start();
}

BspStatus EncoderInstance::Start() noexcept {
  if (!initialized_) {
    return BspStatus::NotInitialized;
  }

  if (started_) {
    return BspStatus::Ok;
  }

  __HAL_TIM_CLEAR_FLAG(htim_, TIM_FLAG_UPDATE);
  __HAL_TIM_ENABLE_IT(htim_, TIM_IT_UPDATE);

  const HAL_StatusTypeDef status =
      HAL_TIM_Encoder_Start(htim_, TIM_CHANNEL_ALL);

  if (status != HAL_OK) {
    __HAL_TIM_DISABLE_IT(htim_, TIM_IT_UPDATE);
    return FromHalStatus(status);
  }

  started_ = true;
  return BspStatus::Ok;
}

BspStatus EncoderInstance::Stop() noexcept {
  if (!initialized_) {
    return BspStatus::NotInitialized;
  }

  __HAL_TIM_DISABLE_IT(htim_, TIM_IT_UPDATE);

  const HAL_StatusTypeDef status = HAL_TIM_Encoder_Stop(htim_, TIM_CHANNEL_ALL);

  if (status == HAL_OK) {
    started_ = false;
  }

  return FromHalStatus(status);
}

std::int64_t EncoderInstance::GetAbsoluteCount() const noexcept {
  return ReadExtendedCount();
}

std::int64_t EncoderInstance::GetCount() const noexcept {
  return ReadExtendedCount() - zero_offset_;
}

std::uint32_t EncoderInstance::GetRawCount() const noexcept {
  return static_cast<std::uint32_t>(__HAL_TIM_GET_COUNTER(htim_));
}

void EncoderInstance::SetZero() noexcept { zero_offset_ = ReadExtendedCount(); }

void EncoderInstance::RouteUpdate(void *context) noexcept {
  static_cast<EncoderInstance *>(context)->OnUpdateInterrupt();
}

void EncoderInstance::OnUpdateInterrupt() noexcept {
  if (__HAL_TIM_IS_TIM_COUNTING_DOWN(htim_)) {
    wrap_count_.fetch_sub(1, std::memory_order_relaxed);
  } else {
    wrap_count_.fetch_add(1, std::memory_order_relaxed);
  }
}

std::int64_t EncoderInstance::ReadExtendedCount() const noexcept {
  // This must run where the timer update IRQ can execute. If UIF is pending
  // while that IRQ is disabled, waiting for a consistent snapshot cannot end.
  for (;;) {
    const std::int32_t high_before =
        wrap_count_.load(std::memory_order_relaxed);

    const std::uint32_t low =
        static_cast<std::uint32_t>(__HAL_TIM_GET_COUNTER(htim_));

    const bool update_pending =
        (__HAL_TIM_GET_FLAG(htim_, TIM_FLAG_UPDATE) != RESET);

    const std::int32_t high_after = wrap_count_.load(std::memory_order_relaxed);

    if ((high_before == high_after) && !update_pending) {
      return static_cast<std::int64_t>(high_before) *
                 static_cast<std::int64_t>(counter_period_) +
             static_cast<std::int64_t>(low);
    }
  }
}
