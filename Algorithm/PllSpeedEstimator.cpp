#include "PllSpeedEstimator.hpp"
#include <cmath>

void PllSpeedEstimator::Reset(std::int64_t count) noexcept {
  previous_count_ = count;
  residual_ = speed_ = 0.f;
  ready_ = true;
}

PllSpeedEstimator::Status
PllSpeedEstimator::Update(std::int64_t count, float dt_s,
                          float &counts_per_s) noexcept {
  if (!ready_)
    return Status::NotReset;
  if (!std::isfinite(config_.kp) || !std::isfinite(config_.ki) ||
      config_.kp <= 0 || config_.ki <= 0)
    return Status::InvalidGain;
  if (!std::isfinite(dt_s) || dt_s <= 0)
    return Status::InvalidInterval;
  const float alpha = config_.kp * dt_s;
  const float gain = config_.ki * dt_s;
  const float beta = gain * dt_s;
  if (alpha <= 0 || beta <= 0 || 2.f * alpha + beta >= 4.f)
    return Status::UnstableStep;

  // 先按有符号顺序确定方向，再用无符号减法取得幅值，跨零也不会溢出。
  const auto now = static_cast<std::uint64_t>(count);
  const auto last = static_cast<std::uint64_t>(previous_count_);
  const float delta = count >= previous_count_ ? static_cast<float>(now - last)
                                              : -static_cast<float>(last - now);
  const float error = residual_ + delta - speed_ * dt_s;
  const float residual = (1.f - alpha) * error;
  const float speed = speed_ + gain * error;
  if (!std::isfinite(speed) || !std::isfinite(residual))
    return Status::NumericError;

  previous_count_ = count;
  residual_ = residual;
  counts_per_s = speed_ = speed;
  return Status::Ok;
}
