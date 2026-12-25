/**
 * @file PWMInterface.hpp
 * @author Keten (2863861004@qq.com)
 * @brief
 * @version 0.1
 * @date 2026-07-21
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#pragma once

#include "BspStatus.hpp"
#include "stm32f1xx_ll_tim.h"

#include <cstdint>

class PWMInterface {
public:
  enum class Channel : uint8_t {
    Ch1 = 0,
    Ch2,
    Ch3,
    Ch4,
  };

  explicit PWMInterface(TIM_TypeDef *impl) : impl_(impl) {}

  PWMInterface(const PWMInterface &) = delete;
  PWMInterface &operator=(const PWMInterface &) = delete;

  // One owner manages the timer period and all of its channels.
  [[nodiscard]] BspStatus Init() noexcept {
    if (initialized_)
      return BspStatus::Ok;
    if (!IS_TIM_INSTANCE(impl_))
      return BspStatus::InvalidArgument;
    initialized_ = true;
    return BspStatus::Ok;
  }
  ~PWMInterface() {
    if (!initialized_)
      return;
    for (unsigned i = 0; i < 4; ++i)
      if (active_ & (1U << i))
        (void)Stop(static_cast<Channel>(i));
  }
  [[nodiscard]] bool IsRunning(Channel channel) const noexcept {
    const auto i = static_cast<unsigned>(channel);
    return i < 4 && (active_ & (1U << i));
  }
  [[nodiscard]] BspStatus Start(Channel channel) {
    if (auto status = ValidateChannel(channel); !IsOk(status))
      return status;
    if (IsRunning(channel))
      return BspStatus::Ok;
    const auto index = static_cast<unsigned>(channel);
    if (!active_)
      LL_TIM_GenerateEvent_UPDATE(impl_); // 首次输出前装载预置的 CCR
    LL_TIM_CC_EnableChannel(impl_, LL_TIM_CHANNEL_CH1 << (4U * index));
    if (IS_TIM_ADVANCED_INSTANCE(impl_))
      LL_TIM_EnableAllOutputs(impl_);
    LL_TIM_EnableCounter(impl_);
    active_ |= 1U << index;
    return BspStatus::Ok;
  }

  [[nodiscard]] BspStatus Stop(Channel channel) {
    if (auto status = ValidateChannel(channel); !IsOk(status))
      return status;
    if (!IsRunning(channel))
      return BspStatus::Ok;
    const auto index = static_cast<unsigned>(channel);
    LL_TIM_CC_DisableChannel(impl_, LL_TIM_CHANNEL_CH1 << (4U * index));
    active_ &= ~(1U << index);
    if (!active_) {
      if (IS_TIM_ADVANCED_INSTANCE(impl_))
        LL_TIM_DisableAllOutputs(impl_);
      LL_TIM_DisableCounter(impl_);
    }
    return BspStatus::Ok;
  }

  [[nodiscard]] BspStatus SetCompare(Channel channel, uint32_t compare) {
    if (auto status = ValidateChannel(channel); !IsOk(status))
      return status;
    if ((static_cast<uint64_t>(compare) > GetPeriodTicks()) ||
        (compare > UINT16_MAX)) {
      return BspStatus::InvalidArgument;
    }

    Compare(channel) = compare;
    return BspStatus::Ok;
  }

  // Changes ARR for the whole timer. Existing CCR values are not rescaled.
  [[nodiscard]] BspStatus SetPeriodTicks(uint32_t period_ticks) {
    if (!initialized_)
      return BspStatus::NotInitialized;
    if (active_)
      return BspStatus::Busy;
    if ((period_ticks == 0U) ||
        ((static_cast<uint64_t>(period_ticks) - 1U) > UINT16_MAX)) {
      return BspStatus::InvalidArgument;
    }

    LL_TIM_SetAutoReload(impl_, period_ticks - 1U);
    return BspStatus::Ok;
  }

  // duty range: 0..1000. The result is rounded to the nearest timer tick.
  [[nodiscard]] BspStatus SetDutyPermille(Channel channel, uint16_t duty) {
    if (duty > 1000U) {
      return BspStatus::InvalidArgument;
    }

    const uint64_t compare = (GetPeriodTicks() * duty + 500U) / 1000U;

    // At full ARR range, ARR + 1 cannot be represented by CCR. Reject this
    // special 100% case instead of allowing it to wrap to zero in hardware.
    if (compare > UINT16_MAX) {
      return BspStatus::InvalidArgument;
    }

    return SetCompare(channel, static_cast<uint32_t>(compare));
  }

  // duty range: 0..100.
  [[nodiscard]] BspStatus SetDutyPercent(Channel channel, uint8_t duty) {
    if (duty > 100U) {
      return BspStatus::InvalidArgument;
    }

    return SetDutyPermille(channel, static_cast<uint16_t>(duty) * 10U);
  }

  [[nodiscard]] BspStatus GetCompare(Channel channel,
                                     std::uint32_t &compare) const noexcept {
    const auto status = ValidateChannel(channel);
    if (!IsOk(status))
      return status;
    compare = Compare(channel);
    return BspStatus::Ok;
  }

  [[nodiscard]] uint64_t GetPeriodTicks() const {
    if (!initialized_)
      return 0U;
    return static_cast<uint64_t>(LL_TIM_GetAutoReload(impl_)) + 1U;
  }

  // Forces an update event and may truncate the current PWM period.
  [[nodiscard]] BspStatus ApplyUpdate() {
    if (!initialized_)
      return BspStatus::NotInitialized;
    LL_TIM_GenerateEvent_UPDATE(impl_);
    return BspStatus::Ok;
  }

private:
  [[nodiscard]] BspStatus ValidateChannel(Channel channel) const noexcept {
    if (!initialized_)
      return BspStatus::NotInitialized;
    return channel <= Channel::Ch4 ? BspStatus::Ok : BspStatus::InvalidArgument;
  }

  volatile std::uint32_t &Compare(Channel channel) const noexcept {
    switch (channel) {
    case Channel::Ch1:
      return impl_->CCR1;
    case Channel::Ch2:
      return impl_->CCR2;
    case Channel::Ch3:
      return impl_->CCR3;
    default:
      return impl_->CCR4;
    }
  }

  TIM_TypeDef *impl_;
  bool initialized_{false};
  unsigned active_{0};
};
