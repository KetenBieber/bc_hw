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
#include "InterruptGuard.hpp"
#include "TimerInterface.hpp"

#include "TimerClock.hpp"

TimerInterface::~TimerInterface() { (void)DeInit(); }

BspStatus TimerInterface::DeInit() noexcept {
  if (!initialized_)
    return BspStatus::Ok;
  const auto status = Stop();
  if (!IsOk(status))
    return status;
  initialized_ = false;
  return BspStatus::Ok;
}

TimerInterface::TimerInterface(TIM_TypeDef *timer, UpdateCallback callback,
                               void *context) noexcept
    : timer_(timer), callback_(callback), callback_context_(context) {}

BspStatus
TimerInterface::ValidateUpdateRate(std::uint32_t expected_hz) const noexcept {
  if (!timer_ || expected_hz == 0U) {
    return BspStatus::InvalidArgument;
  }

  const auto timer_hz = InternalClockHz();
  if (!timer_hz)
    return BspStatus::InvalidConfiguration;
  const auto *tim = timer_;
  const auto ticks = (tim->PSC + 1ULL) * (tim->ARR + 1ULL) *
                     (IS_TIM_ADVANCED_INSTANCE(tim) ? tim->RCR + 1ULL : 1ULL);
  if (tim->ARR == 0U || timer_hz % expected_hz != 0U ||
      timer_hz / expected_hz != ticks)
    return BspStatus::InvalidConfiguration;
  return BspStatus::Ok;
}

std::uint32_t TimerInterface::InternalClockHz() const noexcept {
  const auto *tim = timer_;
  if (!IS_TIM_INSTANCE(tim) ||
      (tim->CR1 & (TIM_CR1_DIR | TIM_CR1_CMS | TIM_CR1_OPM | TIM_CR1_UDIS)) ||
      (tim->SMCR & (TIM_SMCR_SMS | TIM_SMCR_ECE))) {
    return 0;
  }

  return TimerClockHz(tim);
}

std::uint64_t TimerInterface::GetExtendedTicks() const noexcept {
  if (!started_)
    return 0;
  InterruptGuard guard;
  auto base = completed_ticks_;
  auto low = GetRawCount();
  if (LL_TIM_IsActiveFlag_UPDATE(timer_)) {
    // UIF 尚未结算。重读溢出后的 CNT，不清标志，不影响原调度回调。
    low = GetRawCount();
    base += GetPeriodTicks();
  }
  return base + low;
}

BspStatus TimerInterface::Init() noexcept {
  if (initialized_)
    return BspStatus::Ok;
  if (!IS_TIM_INSTANCE(timer_)) {
    return BspStatus::InvalidArgument;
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

  completed_ticks_ = 0;
  LL_TIM_ClearFlag_UPDATE(timer_);
  started_ = true;
  LL_TIM_EnableIT_UPDATE(timer_);
  LL_TIM_EnableCounter(timer_);
  return BspStatus::Ok;
}

BspStatus TimerInterface::Stop() noexcept {
  if (!initialized_) {
    return BspStatus::NotInitialized;
  }

  if (!started_) {
    return BspStatus::Ok;
  }

  LL_TIM_DisableIT_UPDATE(timer_);
  LL_TIM_DisableCounter(timer_);
  started_ = false;
  return BspStatus::Ok;
}

std::uint32_t TimerInterface::GetRawCount() const noexcept {
  return initialized_ ? static_cast<std::uint32_t>(LL_TIM_GetCounter(timer_))
                      : 0U;
}

std::uint64_t TimerInterface::GetPeriodTicks() const noexcept {
  return initialized_
             ? static_cast<std::uint64_t>(LL_TIM_GetAutoReload(timer_)) + 1ULL
             : 0ULL;
}

void TimerInterface::OnInterrupt() noexcept {
  if (!started_ || !(timer_->DIER & timer_->SR & TIM_SR_UIF))
    return;
  LL_TIM_ClearFlag_UPDATE(timer_);
  completed_ticks_ += GetPeriodTicks();
  if (callback_ != nullptr) {
    callback_(callback_context_);
  }
}
