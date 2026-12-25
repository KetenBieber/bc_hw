#include "PllSpeedEstimator.hpp"
#include <cmath>

void PllSpeedEstimator::Reset(std::int64_t count) noexcept {
  previous_count_ = count;
  residual_ = speed_ = 0.f;
  input_ = Input::Count;
}

void PllSpeedEstimator::ResetDelta() noexcept {
  residual_ = speed_ = 0.f;
  input_ = Input::Delta;
}

PllSpeedEstimator::Status
PllSpeedEstimator::Update(std::int64_t count, float dt_s,
                          float &counts_per_s) noexcept {
  if (input_ != Input::Count)
    return Status::NotReset;
  // 先按有符号顺序确定方向，再用无符号减法取得幅值，跨零也不会溢出。
  const auto now = static_cast<std::uint64_t>(count);
  const auto last = static_cast<std::uint64_t>(previous_count_);
  const float delta = count >= previous_count_ ? static_cast<float>(now - last)
                                              : -static_cast<float>(last - now);
  const auto status = Correct(delta, dt_s, counts_per_s);
  if (status == Status::Ok)
    previous_count_ = count;
  return status;
}

PllSpeedEstimator::Status
PllSpeedEstimator::UpdateDelta(float delta_count, float dt_s,
                               float &counts_per_s) noexcept {
  if (input_ != Input::Delta)
    return Status::NotReset;
  if (!std::isfinite(delta_count))
    return Status::InvalidDelta;
  return Correct(delta_count, dt_s, counts_per_s);
}

PllSpeedEstimator::Status
PllSpeedEstimator::Correct(float delta, float dt_s, float &counts_per_s) noexcept {
  if (!std::isfinite(kp_) || !std::isfinite(ki_) || kp_ <= 0 || ki_ <= 0)
    return Status::InvalidGain;
  if (!std::isfinite(dt_s) || dt_s <= 0)
    return Status::InvalidInterval;
  const float alpha = kp_ * dt_s;
  const float gain = ki_ * dt_s;
  const float beta = gain * dt_s;
  if (alpha <= 0 || beta <= 0 || 2.f * alpha + beta >= 4.f)
    return Status::UnstableStep;

  const float error = residual_ + delta - speed_ * dt_s;
  const float residual = (1.f - alpha) * error;
  const float speed = speed_ + gain * error;
  if (!std::isfinite(speed) || !std::isfinite(residual))
    return Status::NumericError;

  residual_ = residual;
  counts_per_s = speed_ = speed;
  return Status::Ok;
}
