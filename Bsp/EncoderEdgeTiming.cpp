/**
 * @file EncoderEdgeTiming.cpp
 * @author Keten (2863861004@qq.com)
 * @brief
 * @version 0.1
 * @date 2026-12-23
 *
 * @copyright Copyright (c) 2026
 *
 */
#include "EncoderEdgeTiming.hpp"
#include "TimerInterface.hpp"

namespace {
constexpr auto kCompareInterrupts = TIM_IT_CC3 | TIM_IT_CC4;
constexpr auto kCompareFlags = TIM_FLAG_CC3 | TIM_FLAG_CC4;
} // namespace

BspStatus EncoderEdgeTiming::Enable(const TimerInterface &clock) noexcept {
  if (!encoder_.IsRunning() || !clock.IsRunning())
    return BspStatus::NotInitialized;
  if (clock_)
    return clock_ == &clock ? BspStatus::Ok : BspStatus::ResourceConflict;

  const auto hz = clock.GetTickFrequencyHz();
  htim_ = encoder_.BorrowChannels(this, RouteCompare);
  if (!htim_)
    return BspStatus::ResourceConflict;
  const auto &tim = *htim_->Instance;
  if (!hz || tim.ARR != 65535 || tim.PSC != 0 ||
      (tim.SMCR & TIM_SMCR_SMS) != TIM_ENCODERMODE_TI12 ||
      (tim.CCMR1 & TIM_CCMR1_CC1S) != TIM_ICSELECTION_DIRECTTI ||
      (tim.CCMR1 & TIM_CCMR1_CC2S) != TIM_CCMR1_CC2S_0) {
    encoder_.ReleaseChannels(this);
    return BspStatus::InvalidConfiguration;
  }
  if (tim.CCMR2 != 0 || (tim.CCER & (TIM_CCER_CC3E | TIM_CCER_CC4E)) ||
      (tim.DIER & (kCompareInterrupts | TIM_DMA_CC3 | TIM_DMA_CC4))) {
    encoder_.ReleaseChannels(this);
    return BspStatus::ResourceConflict;
  }

  const auto mask = __get_PRIMASK();
  __disable_irq();
  clock_ = &clock;
  clock_hz_ = hz;
  edges_ = {};
  ArmAdjacentCounts(static_cast<std::uint16_t>(encoder_.GetRawCount()));
  __HAL_TIM_CLEAR_FLAG(htim_, kCompareFlags);
  __HAL_TIM_ENABLE_IT(htim_, kCompareInterrupts);
  __set_PRIMASK(mask);
  return BspStatus::Ok;
}

void EncoderEdgeTiming::Disable() noexcept {
  if (!clock_)
    return;
  const auto mask = __get_PRIMASK();
  __disable_irq();
  __HAL_TIM_DISABLE_IT(htim_, kCompareInterrupts);
  __HAL_TIM_CLEAR_FLAG(htim_, kCompareFlags);
  clock_ = nullptr;
  clock_hz_ = 0;
  encoder_.ReleaseChannels(this);
  htim_ = nullptr;
  __set_PRIMASK(mask);
}

void EncoderEdgeTiming::ArmAdjacentCounts(std::uint16_t raw) noexcept {
  // 两个比较值跟随位置滚动。TI12 解码后的任一相变化都能命中相邻一格。
  __HAL_TIM_SET_COMPARE(htim_, TIM_CHANNEL_3,
                        static_cast<std::uint16_t>(raw + 1U));
  __HAL_TIM_SET_COMPARE(htim_, TIM_CHANNEL_4,
                        static_cast<std::uint16_t>(raw - 1U));
  last_raw_ = raw;
}

void EncoderEdgeTiming::RouteCompare(void *context) noexcept {
  static_cast<EncoderEdgeTiming *>(context)->OnCompareInterrupt();
}

void EncoderEdgeTiming::OnCompareInterrupt() noexcept {
  if (!clock_)
    return;
  const auto now = clock_->GetExtendedTicks();
  const auto raw = static_cast<std::uint16_t>(__HAL_TIM_GET_COUNTER(htim_));
  const bool down = htim_->Channel == HAL_TIM_ACTIVE_CHANNEL_4;
  const auto expected =
      static_cast<std::uint16_t>(down ? last_raw_ - 1U : last_raw_ + 1U);
  ArmAdjacentCounts(raw);

  // HAL 已清本次比较标志。漏格、重叠中断或时间不连续时舍弃整段。
  if (raw != expected || down != __HAL_TIM_IS_TIM_COUNTING_DOWN(htim_) ||
      (htim_->Instance->SR & kCompareFlags) || !clock_->IsRunning() ||
      (edges_.has_edge && now <= edges_.last_ticks)) {
    ++edges_.faults;
    edges_.has_edge = false;
    return;
  }
  if (edges_.has_edge && down == edges_.down) {
    edges_.previous_ticks = edges_.last_ticks;
    ++edges_.periods;
  } else {
    // 反向首次越界可能刚刚走回同一条边界，不能当作走完了一格。
    edges_.first_ticks = now;
    edges_.periods = 0;
    edges_.down = down;
    edges_.has_edge = true;
  }
  edges_.last_ticks = now;
}

BspStatus EncoderEdgeTiming::Read(EncoderSample &sample,
                                  bool restart_timing) noexcept {
  if (!clock_ || !encoder_.IsRunning())
    return BspStatus::NotInitialized;
  if (!clock_->IsRunning())
    return BspStatus::HardwareError;

  const auto mask = __get_PRIMASK();
  __disable_irq();
  sample.count = encoder_.GetAbsoluteCount();
  sample.now_ticks = clock_->GetExtendedTicks();
  const auto raw = static_cast<std::uint16_t>(sample.count);
  if (restart_timing) {
    edges_ = {};
    ArmAdjacentCounts(raw);
    __HAL_TIM_CLEAR_FLAG(htim_, kCompareFlags);
  } else if (raw != last_raw_ && !(htim_->Instance->SR & kCompareFlags)) {
    // 重设比较值期间可能已越过下一格。重新对准，不能等到整圈回绕。
    ++edges_.faults;
    edges_.has_edge = false;
    ArmAdjacentCounts(raw);
  } else if (edges_.has_edge &&
             edges_.down != __HAL_TIM_IS_TIM_COUNTING_DOWN(htim_)) {
    // 已看到换向，比较中断仍在挂起。禁止本拍发布旧方向的速度。
    edges_.has_edge = false;
  }
  sample.edges = edges_;
  __set_PRIMASK(mask);
  sample.clock_hz = clock_hz_;
  return BspStatus::Ok;
}
