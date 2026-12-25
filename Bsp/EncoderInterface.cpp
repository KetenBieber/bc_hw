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
#include "InterruptGuard.hpp"

EncoderInterface::~EncoderInterface() { (void)DeInit(); }

BspStatus EncoderInterface::DeInit() noexcept {
  if (!initialized_)
    return BspStatus::Ok;
  const auto status = Stop();
  if (!IsOk(status))
    return status;
  initialized_ = false;
  return BspStatus::Ok;
}

EncoderInterface::EncoderInterface(TIM_TypeDef *timer) noexcept
    : timer_(timer) {}

BspStatus EncoderInterface::Init() noexcept {
  if (initialized_)
    return BspStatus::Ok;
  if (!IS_TIM_INSTANCE(timer_)) {
    return BspStatus::InvalidArgument;
  }

  // CNT 从 0 数到 ARR，含两端。当前 ARR=65535，每 65536 个计数回绕一次。
  counter_period_ =
      static_cast<std::uint64_t>(LL_TIM_GetAutoReload(timer_)) + 1ULL;

  if (counter_period_ < 2ULL) {
    // 非法配置
    return BspStatus::InvalidConfiguration;
  }

  // 记录定时器的净回绕次数，与电机转了几圈无关。
  wrap_count_.store(0, std::memory_order_relaxed);
  // 初始软件零点与 CNT 清零时的位置一致。
  zero_offset_ = 0;

  // 保留 CubeMX 的模式和分频配置，清零计数和更新标志
  LL_TIM_SetCounter(timer_, 0U);
  LL_TIM_ClearFlag_UPDATE(timer_);
  initialized_ = true;
  return BspStatus::Ok;
}

BspStatus EncoderInterface::Start() noexcept {
  if (!initialized_) {
    return BspStatus::NotInitialized;
  }

  if (started_) {
    return BspStatus::Ok;
  }

  LL_TIM_ClearFlag_UPDATE(timer_);
  started_ = true;
  LL_TIM_EnableIT_UPDATE(timer_);
  LL_TIM_CC_EnableChannel(timer_, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH2);
  LL_TIM_EnableCounter(timer_);
  return BspStatus::Ok;
}

BspStatus EncoderInterface::Stop() noexcept {
  if (IsCapturing())
    return BspStatus::ResourceConflict;
  if (!initialized_) {
    return BspStatus::NotInitialized;
  }

  if (!started_) {
    return BspStatus::Ok;
  }
  LL_TIM_DisableIT_UPDATE(timer_);
  LL_TIM_DisableCounter(timer_);
  LL_TIM_CC_DisableChannel(timer_, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH2);
  // 停表后结算最后一次回绕。
  if (LL_TIM_IsActiveFlag_UPDATE(timer_)) {
    LL_TIM_ClearFlag_UPDATE(timer_);
    OnUpdateInterrupt();
  }
  started_ = false;
  return BspStatus::Ok;
}

std::int64_t EncoderInterface::GetAbsoluteCount() const noexcept {
  // 从本次初始化开始累计，调用 SetZero 不会改变这个值。
  return ReadExtendedCount();
}

std::int64_t EncoderInterface::GetCount() const noexcept {
  // 减去最近一次 SetZero 记下的位置，反向越过零点时结果为负。
  return initialized_ ? ReadExtendedCount() - zero_offset_ : 0;
}

std::uint32_t EncoderInterface::GetRawCount() const noexcept {
  if (!initialized_)
    return 0;
  // 只读硬件 CNT，跨过计数边界时数值会跳变。
  return static_cast<std::uint32_t>(LL_TIM_GetCounter(timer_));
}

void EncoderInterface::SetZero() noexcept {
  // 将当前编码值作为零点
  zero_offset_ = ReadExtendedCount();
}

void EncoderInterface::OnInterrupt() noexcept {
  if (!started_)
    return;
  const auto pending = timer_->SR & timer_->DIER;
  if (pending & TIM_SR_UIF) {
    LL_TIM_ClearFlag_UPDATE(timer_);
    OnUpdateInterrupt();
  }
}

void EncoderInterface::OnUpdateInterrupt() noexcept {
  // 正向 65535 → 0 时加一次，反向 0 → 65535 时减一次。
  if (timer_->CR1 & TIM_CR1_DIR) {
    wrap_count_.fetch_sub(1, std::memory_order_relaxed);
  } else {
    wrap_count_.fetch_add(1, std::memory_order_relaxed);
  }
}

std::int64_t EncoderInterface::ReadExtendedCount() const noexcept {
  if (!initialized_) {
    return 0;
  }

  // 累计计数 = 净回绕次数 × (ARR + 1) + CNT。
  // 例如从 0 反转一格，CNT 变为 65535，累计值为 -1 × 65536 + 65535 = -1。
  // 短暂屏蔽中断，避免读到旧的回绕次数和中断处理后的 CNT。硬件仍在计数。
  std::int64_t wraps;
  std::uint32_t low;
  {
    InterruptGuard guard;
    wraps = wrap_count_.load(std::memory_order_relaxed);
    low = GetRawCount();
    if (LL_TIM_IsActiveFlag_UPDATE(timer_)) {
      // UIF 置位表示硬件已回绕，软件还没记账。第一次读数可能在回绕前。
      // UIF 只能表示有事件，须在再次回绕或换向前处理，才能正确判定方向。
      low = GetRawCount();
      // 仅读取快照，不清 UIF，后续由 ISR 或 Stop 正式结算。
      wraps += ((timer_->CR1 & TIM_CR1_DIR) != 0) ? -1 : 1;
    }
  }
  return wraps * static_cast<std::int64_t>(counter_period_) + low;
}
