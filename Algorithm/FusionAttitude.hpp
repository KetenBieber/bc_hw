#pragma once
#include <cmath>
#include <cstdint>
#include <Fusion.h>

// 车体 +X 前、+Y 左、+Z 上，右手正向。六轴航向以启动方向为参考。
class FusionAttitude final {
public:
  struct Vector { float x, y, z; };
  struct State {
    FusionQuaternion quaternion{}; // w,x,y,z，车体到 NWU
    Vector rate_dps{}, bias_dps{};
    float roll_deg{}, pitch_deg{}, yaw_deg{};
    float acceleration_error_deg{}, recovery_trigger{};
    std::uint32_t calibration_samples{};
    bool valid{}, startup{true}, acceleration_ignored{}, acceleration_recovery{};
    bool overrange_recovery{};
  };

  static constexpr unsigned kRateHz = 500;
  void Reset() noexcept;
  // 每个新样本调用一次，periods 是相邻有效帧间的 DRDY 周期数。
  State Update(Vector rate_dps, Vector force_g, unsigned periods) noexcept;

private:
  FusionAhrs ahrs_{};
  FusionBias bias_{};
  Vector first_{}, first_force_{}, sum_{};
  unsigned count_{};
  bool initialized_{};
};
