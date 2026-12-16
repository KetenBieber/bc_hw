#include "GyroEstimator.hpp"

namespace {
constexpr std::uint32_t kSettleMs = 200; // Demo 启动暂态留量，待实板复核
constexpr float kGyroLsbPerDps = 131.f;  // 与当前 ±250 °/s 档对应
} // namespace

void GyroEstimator::Update(const ImuData &imu, bool fresh,
                           DWTInterface &clock) noexcept {
  if (!imu.configured)
    return;
  // 用 SysTick 计量帧间隔，兼容 Release 的空闲休眠。DWT 只测本次计算。
  const std::uint32_t now = imu.timestamp_ms;
  if (!have_frame_ && now - imu.configured_ms < kSettleMs)
    return;
  const auto start = clock.GetTimelineMicroseconds();
  const std::uint32_t elapsed = have_frame_ ? now - previous_frame_ms_ : 0;
  const float seconds = static_cast<float>(elapsed) / 1000.f;
  if (fresh) {
    const auto &v = imu.raw;
    estimator_.Update(
        {v.gx / kGyroLsbPerDps, v.gy / kGyroLsbPerDps, v.gz / kGyroLsbPerDps},
        seconds);
    previous_frame_ms_ = now;
    have_frame_ = true;
    attitude_dt_ms = elapsed;
  } else if (have_frame_) {
    estimator_.CheckAge(seconds);
  }
  attitude = estimator_.GetState();
  attitude_us =
      static_cast<std::uint32_t>(clock.GetTimelineMicroseconds() - start);
  if (attitude_us > max_attitude_us)
    max_attitude_us = attitude_us;
}
