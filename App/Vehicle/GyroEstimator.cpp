#include "GyroEstimator.hpp"
#include "BoardConfig.hpp"

namespace {
constexpr std::uint32_t kSettleMs = 200; // 启动暂态留量，待实板复核
constexpr float kAccelLsbPerG = 16384.f; // ±2 g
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
    // 先换算为浮点数再投影，避免反转原始 -32768
    // 时溢出。两类数据共用同一安装旋转。
    const GyroAttitude::Rates rates{
        v.gx / kGyroLsbPerDps, v.gy / kGyroLsbPerDps, v.gz / kGyroLsbPerDps};
    const GyroAttitude::SpecificForce force{
        v.ax / kAccelLsbPerG, v.ay / kAccelLsbPerG, v.az / kAccelLsbPerG};
    force_g = Board::imu_mount.ToBody(force);
    mount_confirmed = Board::imu_mount_confirmed;
    estimator_.UpdateWithGravity(Board::imu_mount.ToBody(rates), force_g,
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
