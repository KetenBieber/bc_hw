#include "MG513Motor.hpp"
#include "WheelFeedback.hpp"
#include <cmath>

BspStatus MG513Motor::Init() noexcept {
  if (!std::isfinite(config_.counts_per_turn) || config_.counts_per_turn < 1)
    return BspStatus::InvalidConfiguration;
  if (!encoder_.IsRunning() || !driver_.IsReady())
    return BspStatus::NotInitialized;
  if (!initialized_) {
    // 首次采样前，位置零点和测速起点相同。之后只有测速起点随采样推进。
    previous_ = origin_ = encoder_.GetAbsoluteCount();
    initialized_ = true;
  }
  return BspStatus::Ok;
}

BspStatus MG513Motor::Update(float dt_s) noexcept {
  if (!initialized_ || !encoder_.IsRunning())
    return BspStatus::NotInitialized;
  if (!std::isfinite(dt_s) || dt_s <= 0)
    return BspStatus::InvalidArgument;
  // 两种计算共用同一次读数。读取累计值，避免编码器 SetZero 导致转速突跳。
  const auto count = encoder_.GetAbsoluteCount();
  const auto delta =
      WheelFeedback::ForwardCount(count - previous_, config_.reverse_encoder);
  const auto position =
      WheelFeedback::ForwardCount(count - origin_, config_.reverse_encoder);
  // 速度看相邻两次的差值。计数差 × 每个计数对应的圈数 ÷ 秒数 × 60 = rpm。
  const float rpm =
      static_cast<float>(delta) / config_.counts_per_turn * 60.f / dt_s;
  if (!std::isfinite(rpm))
    return BspStatus::InvalidArgument;
  rpm_ = rpm;
  // 位置看从初始化到现在的净变化，反转会抵消之前正转的圈数。
  turns_ = static_cast<float>(position) / config_.counts_per_turn;
  previous_ = count;
  return BspStatus::Ok;
}

BspStatus MG513Motor::SetDrive(std::int16_t permille) noexcept {
  if (!initialized_ || (permille && !encoder_.IsRunning()))
    return BspStatus::NotInitialized;
  if (permille < -1000 || permille > 1000)
    return BspStatus::InvalidArgument;
  return driver_.SetDrive(config_.reverse_drive ? -permille : permille);
}
