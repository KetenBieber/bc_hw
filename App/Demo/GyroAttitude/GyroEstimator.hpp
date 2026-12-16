#pragma once
#include "GyroAttitude.hpp"
#include "ImuSampler.hpp"

// 只在前台处理。每次轮询后调用一次，缺帧时只检查时间，不积分旧值。
class GyroEstimator final {
public:
  void Update(const ImuData &imu, bool fresh, DWTInterface &clock) noexcept;

  GyroDemo::GyroAttitude::State attitude{};
  std::uint32_t attitude_dt_ms{}, attitude_us{}, max_attitude_us{};

private:
  GyroDemo::GyroAttitude estimator_{};
  std::uint32_t previous_frame_ms_{};
  bool have_frame_{};
};
