#include "GyroEstimator.hpp"
#include "BoardConfig.hpp"

void GyroEstimator::Update(const ImuData &imu, std::uint32_t sequence,
                           std::uint32_t timestamp_ms, DWTInterface &clock) noexcept {
  if (timestamp_ms - imu.configured_ms < 200)
    return;
#ifdef BC_HW_IRQ_TIMING
  InterruptTiming scope(timing, Board::kImuAttitudeMarker);
#endif
  const auto start = clock.GetTimelineMicroseconds();
  const auto &v = imu.raw;
  using Vector = FusionAttitude::Vector;
  const auto rates = Board::kImuMount.ToBody(
      Vector{v.gx / 131.f, v.gy / 131.f, v.gz / 131.f});
  const auto force = Board::kImuMount.ToBody(
      Vector{v.ax / 16384.f, v.ay / 16384.f, v.az / 16384.f});
  // 与上帧间隔的 DRDY 周期数（首帧按 1 处理）。
  auto periods = updates ? sequence - latest_.sequence : 1U;
  if (updates && timestamp_ms - latest_.timestamp_ms > 6)
    periods = 4; // 长间断（含 INT 断线）→ 强制重新收敛
  if (periods > 1)
    ++gaps; // 统计丢帧/间断次数，供调试观察
  latest_ = {estimator_.Update(rates, force, periods), timestamp_ms,
             sequence, Board::kImuMountConfirmed};
  ++updates;
  attitude_us = static_cast<std::uint32_t>(clock.GetTimelineMicroseconds() - start);
  if (attitude_us > max_attitude_us)
    max_attitude_us = attitude_us;
}
