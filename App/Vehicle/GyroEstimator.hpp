#pragma once
#include "FusionAttitude.hpp"
#include "ImuSampler.hpp"

// 控制和估计均在前台，ISR 只通知。按值复制，避免跨帧混用角度和角速度。
class GyroEstimator final {
public:
  struct Snapshot {
    FusionAttitude::State attitude{};
    std::uint32_t timestamp_ms{}, sequence{};
    bool mount_confirmed{};
    // valid 表示估计可用。接入电机闭环还需确认安装轴向。
    bool IsFresh(std::uint32_t now_ms) const noexcept {
      return attitude.valid && now_ms - timestamp_ms <= 6;
    }
  };
  void Update(const ImuData &imu, std::uint32_t sequence,
              std::uint32_t timestamp_ms, DWTInterface &clock) noexcept;
  [[nodiscard]] bool ReadForControl(Snapshot &out) const noexcept {
    const auto current = Latest();
    if (!current.attitude.valid || !current.mount_confirmed)
      return false;
    out = current;
    return true;
  }
  [[nodiscard]] Snapshot Latest() const noexcept {
    auto copy = latest_;
    copy.attitude.valid = copy.IsFresh(HAL_GetTick());
    return copy;
  }
  void Invalidate() noexcept { latest_.attitude.valid = false; }
  // 调试观测：本次/峰值姿态估计耗时（µs）、已更新帧数、丢帧数。
  std::uint32_t attitude_us{}, max_attitude_us{}, updates{}, gaps{};

private:
  Snapshot latest_{};
  FusionAttitude estimator_{};
};

extern GyroEstimator gyro;
