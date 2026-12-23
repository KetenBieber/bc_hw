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

#include "HalStatus.hpp"

TimerInterface::~TimerInterface() {
  // Never leave a callback referring to a destroyed object, even on HAL
  // failure.
  if (!IsOk(DeInit())) {
    __HAL_TIM_DISABLE_IT(htim_, TIM_IT_UPDATE);
    (void)TimUpdateRouter::Unbind(htim_, this);
  }
}

BspStatus TimerInterface::DeInit() noexcept {
  if (!initialized_)
    return BspStatus::Ok;
  const auto status = Stop();
  if (!IsOk(status))
    return status;
  if (!TimUpdateRouter::Unbind(htim_, this))
    return BspStatus::ResourceConflict;
  initialized_ = false;
  return BspStatus::Ok;
}

TimerInterface::TimerInterface(TIM_HandleTypeDef *htim, UpdateCallback callback,
                               void *context) noexcept
    : htim_(htim), callback_(callback), callback_context_(context) {}

BspStatus
TimerInterface::ValidateUpdateRate(std::uint32_t expected_hz) const noexcept {
  if (!htim_ || !htim_->Instance || expected_hz == 0U) {
    return BspStatus::InvalidArgument;
  }

  const auto timer_hz = InternalClockHz();
  if (!timer_hz)
    return BspStatus::InvalidConfiguration;
  const auto *tim = htim_->Instance;
  const auto ticks = (tim->PSC + 1ULL) * (tim->ARR + 1ULL) *
                     (IS_TIM_ADVANCED_INSTANCE(tim) ? tim->RCR + 1ULL : 1ULL);
  if (tim->ARR == 0U || timer_hz % expected_hz != 0U ||
      timer_hz / expected_hz != ticks)
    return BspStatus::InvalidConfiguration;
  return BspStatus::Ok;
}

std::uint32_t TimerInterface::InternalClockHz() const noexcept {
  const auto *tim = htim_->Instance;
  if (!IS_TIM_INSTANCE(tim) ||
      (tim->CR1 & (TIM_CR1_DIR | TIM_CR1_CMS | TIM_CR1_OPM | TIM_CR1_UDIS)) ||
      (tim->SMCR & (TIM_SMCR_SMS | TIM_SMCR_ECE))) {
    return 0;
  }

  // STM32F103xB: TIM1 uses APB2, TIM2-4 use APB1. A divided APB
  // supplies twice PCLK to its timers.
  const bool advanced = IS_TIM_ADVANCED_INSTANCE(tim);
  const auto pclk = advanced ? HAL_RCC_GetPCLK2Freq() : HAL_RCC_GetPCLK1Freq();
  return pclk == HAL_RCC_GetHCLKFreq() ? pclk : 2U * pclk;
}

std::uint32_t TimerInterface::GetTickFrequencyHz() const noexcept {
  if (!started_)
    return 0;
  const auto hz = InternalClockHz();
  const auto *tim = htim_->Instance;
  if (!hz || !tim->ARR || (IS_TIM_ADVANCED_INSTANCE(tim) && tim->RCR))
    return 0;
  const auto divisor = tim->PSC + 1U;
  return hz % divisor == 0 ? hz / divisor : 0;
}

std::uint64_t TimerInterface::GetExtendedTicks() const noexcept {
  if (!started_)
    return 0;
  const auto mask = __get_PRIMASK();
  __disable_irq();
  auto base = completed_ticks_;
  auto low = GetRawCount();
  if (__HAL_TIM_GET_FLAG(htim_, TIM_FLAG_UPDATE) != RESET) {
    // UIF 尚未结算。重读溢出后的 CNT，不清标志，不影响原调度回调。
    low = GetRawCount();
    base += GetPeriodTicks();
  }
  __set_PRIMASK(mask);
  return base + low;
}

BspStatus TimerInterface::Init() noexcept {
  if (initialized_)
    return BspStatus::Ok;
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

  completed_ticks_ = 0;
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
  return initialized_ ? static_cast<std::uint32_t>(__HAL_TIM_GET_COUNTER(htim_))
                      : 0U;
}

std::uint64_t TimerInterface::GetPeriodTicks() const noexcept {
  return initialized_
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
  completed_ticks_ += GetPeriodTicks();
  if (callback_ != nullptr) {
    callback_(callback_context_);
  }
}
