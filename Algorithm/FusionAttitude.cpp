#include "FusionAttitude.hpp"

namespace {
constexpr unsigned kStationarySamples = FusionAttitude::kRateHz;
using Vector = FusionAttitude::Vector;
float MaxAbs(Vector v) noexcept {
  return fmaxf(fabsf(v.x), fmaxf(fabsf(v.y), fabsf(v.z)));
}
FusionVector ToFusion(Vector v) noexcept {
  return {{v.x, v.y, v.z}};
}
Vector FromFusion(FusionVector v) noexcept {
  return {v.axis.x, v.axis.y, v.axis.z};
}
} // namespace

void FusionAttitude::Reset() noexcept {
  FusionAhrsInitialise(&ahrs_);
  auto settings = fusionAhrsDefaultSettings;
  settings.sampleRate = kRateHz;
  settings.convention = FusionConventionNwu;
  settings.gyroscopeRange = 250;
  settings.accelerationRejection = 10; // 倾角残差，度
  settings.rejectionTimeout = 5;       // 秒
  FusionAhrsSetSettings(&ahrs_, &settings);
  FusionAhrsRestart(&ahrs_);
  FusionBiasInitialise(&bias_);
  auto bias_settings = fusionBiasDefaultSettings;
  bias_settings.sampleRate = kRateHz;
  FusionBiasSetSettings(&bias_, &bias_settings);
  count_ = 0;
  initialized_ = true;
}

FusionAttitude::State FusionAttitude::Update(Vector rate, Vector force,
                                            unsigned periods) noexcept {
  if (!initialized_)
    Reset();
  State out{};
  const float norm2 = force.x*force.x + force.y*force.y + force.z*force.z;
  if (!std::isfinite(norm2) || !std::isfinite(rate.x) ||
      !std::isfinite(rate.y) || !std::isfinite(rate.z) || !periods)
    return out;

  // 长间断不跨越积分，保留已建立的温漂补偿，重新收敛倾角。
  if (periods > 3) {
    FusionAhrsRestart(&ahrs_);
    periods = 1;
    if (count_ < kStationarySamples)
      count_ = 0;
  }
  if (count_ < kStationarySamples) {
    // 实板上电偏置可能超过原生静止阈值。只在启动静置时提供初值。
    if (!count_) {
      first_ = rate;
      first_force_ = force;
      sum_ = {};
    }
    // 与原实板静置标定相同，容纳约 1.11 g 的模长，同时限制窗口内变化。
    const float dx = force.x - first_force_.x;
    const float dy = force.y - first_force_.y;
    const float dz = force.z - first_force_.z;
    if (norm2 < 0.64f || norm2 > 1.44f || dx*dx + dy*dy + dz*dz > 0.0025f ||
        MaxAbs(rate) >= 10 ||
        MaxAbs({rate.x-first_.x, rate.y-first_.y, rate.z-first_.z}) >= 1) {
      count_ = 0;
      return out;
    }
    sum_.x += rate.x;
    sum_.y += rate.y;
    sum_.z += rate.z;
    out.calibration_samples = ++count_;
    if (count_ < kStationarySamples)
      return out;
    FusionBiasSetOffset(&bias_, FusionVectorScale(ToFusion(sum_), 1.0f/count_));
  }
  out.calibration_samples = count_;
  const auto corrected = FusionBiasUpdate(&bias_, ToFusion(rate));
  FusionAhrsSetSamplePeriod(&ahrs_, static_cast<float>(periods)/kRateHz);
  FusionAhrsUpdateNoMagnetometer(&ahrs_, corrected, ToFusion(force));
  const auto flags = FusionAhrsGetFlags(&ahrs_);
  const auto internal = FusionAhrsGetInternalStates(&ahrs_);
  out.quaternion = FusionAhrsGetQuaternion(&ahrs_);
  const auto angles = FusionQuaternionToEuler(out.quaternion);
  out.roll_deg = angles.angle.roll;
  out.pitch_deg = angles.angle.pitch;
  out.yaw_deg = angles.angle.yaw;
  out.rate_dps = FromFusion(corrected);
  out.bias_dps = FromFusion(FusionBiasGetOffset(&bias_));
  out.startup = flags.startup;
  out.overrange_recovery = flags.overrangeRecovery;
  out.acceleration_recovery = flags.accelerationRecovery;
  out.acceleration_ignored = internal.accelerometerIgnored;
  out.acceleration_error_deg = internal.accelerationError;
  out.recovery_trigger = internal.accelerationRecoveryTrigger;
  out.valid = !flags.startup && !flags.overrangeRecovery &&
              MaxAbs(rate) < 249.9f && std::isfinite(out.pitch_deg) &&
              std::isfinite(out.roll_deg) && std::isfinite(out.yaw_deg);
  return out;
}
