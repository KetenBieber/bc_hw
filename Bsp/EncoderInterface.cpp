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

#include "HalStatus.hpp"

EncoderInterface::~EncoderInterface() {
  // Never leave a callback referring to a destroyed object, even on HAL
  // failure.
  if (!IsOk(DeInit())) {
    __HAL_TIM_DISABLE_IT(htim_, TIM_IT_UPDATE);
    (void)TimUpdateRouter::Unbind(htim_, this);
  }
}

BspStatus EncoderInterface::DeInit() noexcept {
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

EncoderInterface::EncoderInterface(TIM_HandleTypeDef *htim) noexcept
    : htim_(htim) {}

BspStatus EncoderInterface::Init() noexcept {
  if (initialized_)
    return BspStatus::Ok;
  if ((htim_ == nullptr) || (htim_->Instance == nullptr)) {
    return BspStatus::InvalidArgument;
  }

  // CNT 从 0 数到 ARR，含两端。当前 ARR=65535，每 65536 个计数回绕一次。
  counter_period_ =
      static_cast<std::uint64_t>(__HAL_TIM_GET_AUTORELOAD(htim_)) + 1ULL;

  if (counter_period_ < 2ULL) {
    // 非法配置
    return BspStatus::InvalidConfiguration;
  }

  if (!TimUpdateRouter::Bind(htim_, this, &EncoderInterface::RouteUpdate,
                             &EncoderInterface::RouteCompare)) {
    return BspStatus::ResourceConflict;
  }
  // 记录定时器的净回绕次数，与电机转了几圈无关。
  wrap_count_.store(0, std::memory_order_relaxed);
  // 初始软件零点与 CNT 清零时的位置一致。
  zero_offset_ = 0;

  // 保留 CubeMX 的模式和分频配置，清零计数和更新标志
  __HAL_TIM_SET_COUNTER(htim_, 0U);
  __HAL_TIM_CLEAR_FLAG(htim_, TIM_FLAG_UPDATE);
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

BspStatus EncoderInterface::Stop() noexcept {
  if (ChannelsBusy())
    return BspStatus::ResourceConflict;
  if (!initialized_) {
    return BspStatus::NotInitialized;
  }

  if (!started_) {
    return BspStatus::Ok;
  }
  __HAL_TIM_DISABLE_IT(htim_, TIM_IT_UPDATE);
  const HAL_StatusTypeDef status = HAL_TIM_Encoder_Stop(htim_, TIM_CHANNEL_ALL);
  if (status == HAL_OK) {
    // 停表后结算最后一次溢出，避免 Start 清除 UIF 时丢失计数。
    if (__HAL_TIM_GET_FLAG(htim_, TIM_FLAG_UPDATE) != RESET) {
      __HAL_TIM_CLEAR_FLAG(htim_, TIM_FLAG_UPDATE);
      OnUpdateInterrupt();
    }
    started_ = false;
  } else {
    __HAL_TIM_ENABLE_IT(htim_, TIM_IT_UPDATE);
  }
  return FromHalStatus(status);
}

TIM_HandleTypeDef *EncoderInterface::BorrowChannels(
    void *owner, CompareCallback compare) noexcept {
  if (!owner || !started_ || ChannelsBusy())
    return nullptr;
  const auto mask = __get_PRIMASK();
  __disable_irq();
  channel_owner_ = owner;
  compare_ = compare;
  __set_PRIMASK(mask);
  return htim_;
}

void EncoderInterface::ReleaseChannels(const void *owner) noexcept {
  if (owner != channel_owner_)
    return;
  const auto mask = __get_PRIMASK();
  __disable_irq();
  compare_ = nullptr;
  channel_owner_ = nullptr;
  __set_PRIMASK(mask);
}

void EncoderInterface::RouteCompare(void *context) noexcept {
  auto &encoder = *static_cast<EncoderInterface *>(context);
  if (encoder.compare_)
    encoder.compare_(encoder.channel_owner_);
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
  return static_cast<std::uint32_t>(__HAL_TIM_GET_COUNTER(htim_));
}

void EncoderInterface::SetZero() noexcept {
  // 将当前编码值作为零点
  zero_offset_ = ReadExtendedCount();
}

void EncoderInterface::RouteUpdate(void *context) noexcept {
  static_cast<EncoderInterface *>(context)->OnUpdateInterrupt();
}

void EncoderInterface::OnUpdateInterrupt() noexcept {
  // 正向 65535 → 0 时加一次，反向 0 → 65535 时减一次。
  if (__HAL_TIM_IS_TIM_COUNTING_DOWN(htim_)) {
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
  const auto saved_primask = __get_PRIMASK();
  __disable_irq();
  std::int64_t wraps = wrap_count_.load(std::memory_order_relaxed);
  auto low = GetRawCount();
  if (__HAL_TIM_GET_FLAG(htim_, TIM_FLAG_UPDATE) != RESET) {
    // UIF 置位表示硬件已回绕，软件还没记账。第一次读数可能在回绕前。
    // UIF 只能表示有事件，须在再次回绕或换向前处理，才能正确判定方向。
    low = GetRawCount();
    // 仅读取快照，不清 UIF，后续由 ISR 或 Stop 正式结算。
    wraps += __HAL_TIM_IS_TIM_COUNTING_DOWN(htim_) ? -1 : 1;
  }
  __set_PRIMASK(saved_primask);
  return wraps * static_cast<std::int64_t>(counter_period_) + low;
}
