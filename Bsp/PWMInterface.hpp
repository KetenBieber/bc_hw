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

#include "HalStatus.hpp"
#include "TimUpdateRouter.hpp"

#include <cstdint>

class PWMInterface {
public:
  enum class Channel : uint8_t {
    Ch1 = 0,
    Ch2,
    Ch3,
    Ch4,
  };

  explicit PWMInterface(TIM_HandleTypeDef &impl) : impl_(impl) {}

  PWMInterface(const PWMInterface &) = delete;
  PWMInterface &operator=(const PWMInterface &) = delete;

  // One owner manages the timer period and all of its channels.
  [[nodiscard]] BspStatus Init() noexcept {
    if (initialized_)
      return BspStatus::Ok;
    if (!impl_.Instance || !IS_TIM_INSTANCE(impl_.Instance))
      return BspStatus::InvalidArgument;
    if (!TimUpdateRouter::Reserve(&impl_, this))
      return BspStatus::ResourceConflict;
    initialized_ = true;
    return BspStatus::Ok;
  }
  // One foreground device per channel. App retains start/stop authority.
  [[nodiscard]] BspStatus BindChannel(Channel channel,
                                      const void *owner) noexcept {
    if (!owner)
      return BspStatus::InvalidArgument;
    uint32_t id;
    const auto status = ValidateChannel(channel, id);
    if (!IsOk(status))
      return status;
    auto &current = owners_[static_cast<unsigned>(channel)];
    if (current && current != owner)
      return BspStatus::ResourceConflict;
    current = owner;
    return BspStatus::Ok;
  }
  void UnbindChannel(Channel channel, const void *owner) noexcept {
    const auto i = static_cast<unsigned>(channel);
    if (i < 4 && owners_[i] == owner)
      owners_[i] = nullptr;
  }
  ~PWMInterface() {
    if (!initialized_)
      return;
    for (unsigned i = 0; i < 4; ++i)
      if (active_ & (1U << i))
        (void)Stop(static_cast<Channel>(i));
    (void)TimUpdateRouter::Unbind(&impl_, this);
  }
  [[nodiscard]] bool IsRunning(Channel channel) const noexcept {
    const auto i = static_cast<unsigned>(channel);
    return i < 4 && (active_ & (1U << i));
  }
  [[nodiscard]] BspStatus Start(Channel channel) {
    uint32_t hal_channel = 0U;
    const BspStatus status = ValidateChannel(channel, hal_channel);
    if (status != BspStatus::Ok) {
      return status;
    }

    if (IsRunning(channel))
      return BspStatus::Ok;
    const auto result = FromHalStatus(HAL_TIM_PWM_Start(&impl_, hal_channel));
    if (IsOk(result))
      active_ |= (1U << static_cast<unsigned>(channel));
    return result;
  }

  [[nodiscard]] BspStatus Stop(Channel channel) {
    uint32_t hal_channel = 0U;
    const BspStatus status = ValidateChannel(channel, hal_channel);
    if (status != BspStatus::Ok) {
      return status;
    }

    if (!IsRunning(channel))
      return BspStatus::Ok;
    const auto result = FromHalStatus(HAL_TIM_PWM_Stop(&impl_, hal_channel));
    if (IsOk(result))
      active_ &= ~(1U << static_cast<unsigned>(channel));
    return result;
  }

  [[nodiscard]] BspStatus SetCompare(Channel channel, uint32_t compare) {
    uint32_t hal_channel = 0U;
    const BspStatus status = ValidateChannel(channel, hal_channel);
    if (status != BspStatus::Ok) {
      return status;
    }

    if ((static_cast<uint64_t>(compare) > GetPeriodTicks()) ||
        (compare > GetMaxCounterValue())) {
      return BspStatus::InvalidArgument;
    }

    __HAL_TIM_SET_COMPARE(&impl_, hal_channel, compare);
    return BspStatus::Ok;
  }

  // Changes ARR for the whole timer. Existing CCR values are not rescaled.
  [[nodiscard]] BspStatus SetPeriodTicks(uint32_t period_ticks) {
    if (!initialized_)
      return BspStatus::NotInitialized;
    if (active_)
      return BspStatus::Busy;
    if ((period_ticks == 0U) || ((static_cast<uint64_t>(period_ticks) - 1U) >
                                 GetMaxCounterValue())) {
      return BspStatus::InvalidArgument;
    }

    __HAL_TIM_SET_AUTORELOAD(&impl_, period_ticks - 1U);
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
    if (compare > GetMaxCounterValue()) {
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
    uint32_t hal_channel = 0U;
    const auto status = ValidateChannel(channel, hal_channel);
    if (!IsOk(status))
      return status;
    compare = __HAL_TIM_GET_COMPARE(&impl_, hal_channel);
    return BspStatus::Ok;
  }

  // uint64_t is required to represent 2^32 ticks when ARR == UINT32_MAX.
  [[nodiscard]] uint64_t GetPeriodTicks() const {
    if (!initialized_)
      return 0U;
    return static_cast<uint64_t>(__HAL_TIM_GET_AUTORELOAD(&impl_)) + 1U;
  }

  // Forces an update event and may truncate the current PWM period.
  [[nodiscard]] BspStatus ApplyUpdate() {
    if (!initialized_)
      return BspStatus::NotInitialized;
    return FromHalStatus(HAL_TIM_GenerateEvent(&impl_, TIM_EVENTSOURCE_UPDATE));
  }

private:
  [[nodiscard]] static bool ToHalChannel(Channel channel,
                                         uint32_t &hal_channel) {
    switch (channel) {
    case Channel::Ch1:
      hal_channel = TIM_CHANNEL_1;
      return true;
    case Channel::Ch2:
      hal_channel = TIM_CHANNEL_2;
      return true;
    case Channel::Ch3:
      hal_channel = TIM_CHANNEL_3;
      return true;
    case Channel::Ch4:
      hal_channel = TIM_CHANNEL_4;
      return true;
    }

    return false;
  }

  [[nodiscard]] BspStatus ValidateChannel(Channel channel,
                                          uint32_t &hal_channel) const {
    if (!initialized_)
      return BspStatus::NotInitialized;
    if (!ToHalChannel(channel, hal_channel)) {
      return BspStatus::InvalidArgument;
    }

    if (!IS_TIM_CCX_INSTANCE(impl_.Instance, hal_channel)) {
      return BspStatus::InvalidConfiguration;
    }

    return BspStatus::Ok;
  }

  [[nodiscard]] uint32_t GetMaxCounterValue() const {
    return IS_TIM_32B_COUNTER_INSTANCE(impl_.Instance) ? UINT32_MAX
                                                       : UINT16_MAX;
  }

  TIM_HandleTypeDef &impl_;
  bool initialized_{false};
  unsigned active_{0};
  const void *owners_[4]{};
};
