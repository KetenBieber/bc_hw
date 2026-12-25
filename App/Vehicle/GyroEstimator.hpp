#pragma once
#include "SystemTick.h"
#include "FusionAttitude.hpp"
#include "DWTInterface.hpp"
#include "MPU6050.hpp"
#include "InterruptTiming.hpp"

// 前台采集结果。失败保留最后一帧，只有 ReadFrame 返回 true 才能消费新数据。
struct ImuData {
  MPU6050<HardwareI2C>::Sample raw{};
  BspStatus status{BspStatus::NotInitialized};
  BspStatus last_error{BspStatus::Ok};
  bool configured{};
  std::uint32_t configured_ms{}, timestamp_ms{};
  std::uint32_t init_attempts{}, samples{}, busy{}, errors{};
  std::uint32_t read_us{}, max_read_us{}, interval_us{};
  std::uint64_t last_ok_us{};
  std::uint32_t coalesced{};
};

// 估计和快照读取限前台。PendSV 不可直接并发读取多字段快照。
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
  void Update(const ImuData &imu, std::uint32_t sequence, std::uint32_t timestamp_ms,
              DWTInterface &clock) noexcept;
  [[nodiscard]] bool ReadForControl(Snapshot &out) const noexcept {
    const auto current = Latest();
    if (!current.attitude.valid || !current.mount_confirmed)
      return false;
    out = current;
    return true;
  }
  [[nodiscard]] Snapshot Latest() const noexcept {
    auto copy = latest_;
    copy.attitude.valid = copy.IsFresh(GetMilliseconds());
    return copy;
  }
  void Invalidate() noexcept { latest_.attitude.valid = false; }
#ifdef BC_HW_IRQ_TIMING
  TaskTiming timing{};
#endif
  // 调试观测：本次/峰值姿态估计耗时（µs）、已更新帧数、丢帧数。
  std::uint32_t attitude_us{}, max_attitude_us{}, updates{}, gaps{};

private:
  Snapshot latest_{};
  FusionAttitude estimator_{};
};

extern GyroEstimator gyro;
