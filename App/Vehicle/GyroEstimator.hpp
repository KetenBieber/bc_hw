#pragma once
#include "GyroAttitude.hpp"
#include "ImuSampler.hpp"

// 只在前台处理。每次轮询后调用一次，缺帧时只检查时间，不积分旧值。
class GyroEstimator final {
public:
  void Update(const ImuData &imu, bool fresh, DWTInterface &clock) noexcept;

  GyroAttitude::State attitude{};
  GyroAttitude::SpecificForce force_g{}; // 按当前安装配置转换后的最新比力
  bool mount_confirmed{}; // false 时仅作试算，不能据此确定车身正负号
  std::uint32_t attitude_dt_ms{}, attitude_us{}, max_attitude_us{};

private:
  GyroAttitude estimator_{};
  std::uint32_t previous_frame_ms_{};
  bool have_frame_{};
};
