#include "GyroAttitude.hpp"
#include <algorithm>
#include <cmath>

namespace {
constexpr float kRad = 0.01745329252f;
constexpr float kRangeDps = 249.9f; // ±250 °/s 档，接近剪切时不再相信积分
// 本板静止时 X 轴约 7.4 °/s。绝对值只排除明显转动，稳定性另看首帧差。
constexpr float kMaxStartupRateDps = 10.f;
constexpr float kStillChangeDps = 1.f;

using Force = GyroAttitude::SpecificForce;
constexpr float kGravityTauS = 0.5f; // 互补滤波时间常数，待台架整定
constexpr float kMinStartupG = 0.8f;
constexpr float kMaxStartupG = 1.2f;
constexpr float kNormToleranceG = 0.08f;
constexpr float kMinGravityCos = 0.9396926f; // cos(20°)
constexpr float kMaxForceChangeG = 0.05f;

float Length(Force a) noexcept {
  return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
}

bool Within(GyroAttitude::Rates v, float limit) noexcept {
  return std::abs(v.x) < limit && std::abs(v.y) < limit &&
         std::abs(v.z) < limit;
}
} // namespace

void GyroAttitude::Calibrate(Rates v, const SpecificForce *force) noexcept {
  // 只能排除明显运动，匀速慢转与零偏在纯陀螺数据中无法区分。
  if (!state_.calibration_samples)
    first_ = v;
  if (!Within(v, kMaxStartupRateDps) ||
      !Within({v.x - first_.x, v.y - first_.y, v.z - first_.z},
              kStillChangeDps)) {
    Reset();
    return;
  }
  if (force) {
    const auto a = *force;
    if (!state_.calibration_samples)
      first_force_ = a;
    // 允许本板静止模长约 1.1 g，窗口中发生明显加速或倾转则重新累计。
    const float norm = Length(a);
    const Force change{a.x - first_force_.x, a.y - first_force_.y,
                       a.z - first_force_.z};
    if (!(norm >= kMinStartupG && norm <= kMaxStartupG) || Length(change) > kMaxForceChangeG) {
      Reset();
      return;
    }
    force_sum_.x += a.x;
    force_sum_.y += a.y;
    force_sum_.z += a.z;
  }
  sum_.x += v.x;
  sum_.y += v.y;
  sum_.z += v.z;
  if (++state_.calibration_samples == kCalibrationSamples) {
    constexpr float n = kCalibrationSamples;
    state_.bias_dps = {sum_.x / n, sum_.y / n, sum_.z / n};
    state_.phase = Phase::Tracking;
    if (force)
      AlignToGravity();
    UpdateEuler();
  }
}

void GyroAttitude::AlignToGravity() noexcept {
  // 静止时比力指向上方。ZYX 初始偏航取零，不能用重力确定正北。
  const auto [x, y, z] = force_sum_;
  state_.reference_g = Length(force_sum_) / kCalibrationSamples;
  const float roll = (y == 0.f && z == 0.f) ? 0.f : std::atan2(y, z);
  const float pitch = std::atan2(-x, std::sqrt(y * y + z * z));
  const float cr = std::cos(roll / 2), sr = std::sin(roll / 2);
  const float cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
  state_.q = {cp * cr, cp * sr, sp * cr, -sp * sr};
  state_.gravity_used = true;
}

void GyroAttitude::Interrupt(Phase reason) noexcept {
  if (state_.phase == Phase::Calibrating) {
    Reset();
  } else if (state_.phase == Phase::Tracking) {
    // 锁存首次失效原因，避免未知转角被悄悄当作零。
    state_.phase = reason;
    state_.euler_valid = false;
  }
}

void GyroAttitude::CheckAge(float elapsed_s) noexcept {
  state_.gravity_used = false;
  if (!std::isfinite(elapsed_s) || elapsed_s < 0.f)
    Interrupt(Phase::InvalidInput);
  else if (elapsed_s > kMaxDtS)
    Interrupt(Phase::Gap);
}

void GyroAttitude::Update(Rates v, float dt_s) noexcept {
  Step(v, nullptr, dt_s);
}

void GyroAttitude::UpdateWithGravity(Rates v, SpecificForce a,
                                     float dt_s) noexcept {
  Step(v, &a, dt_s);
}

void GyroAttitude::Step(Rates v, const SpecificForce *force,
                        float dt_s) noexcept {
  state_.gravity_used = false;
  if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z) ||
      !std::isfinite(dt_s) || dt_s < 0.f) {
    Interrupt(Phase::InvalidInput);
    return;
  }
  if (!Within(v, kRangeDps)) {
    Interrupt(Phase::Saturated);
    return;
  }
  if (dt_s > kMaxDtS || (dt_s == 0.f && state_.calibration_samples))
    Interrupt(Phase::Gap);
  if (state_.phase == Phase::Calibrating) {
    Calibrate(v, force);
  } else if (state_.phase == Phase::Tracking) {
    const auto b = state_.bias_dps;
    state_.rate_dps = {v.x - b.x, v.y - b.y, v.z - b.z};
    Integrate(dt_s);
    if (force)
      CorrectTilt(*force, dt_s);
    UpdateEuler();
  }
}

void GyroAttitude::Integrate(float dt_s) noexcept {
  // 将本段机体系角速度视为常量，构造旋转增量 dq。小角时 sin(h)/h 趋近 1。
  const auto v = state_.rate_dps;
  const float scale = 0.5f * dt_s * kRad;
  const float h = scale * std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
  const float s = scale * (h < 1e-4f ? 1.f : std::sin(h) / h);
  const Quaternion d{std::cos(h), v.x * s, v.y * s, v.z * s};

  // 机体系增量右乘 q，保留绕不同轴旋转的先后顺序。
  const auto q = state_.q;
  const Quaternion a{q.w * d.w - q.x * d.x - q.y * d.y - q.z * d.z,
                     q.w * d.x + q.x * d.w + q.y * d.z - q.z * d.y,
                     q.w * d.y - q.x * d.z + q.y * d.w + q.z * d.x,
                     q.w * d.z + q.x * d.y - q.y * d.x + q.z * d.w};
  const float inv =
      1.f / std::sqrt(a.w * a.w + a.x * a.x + a.y * a.y + a.z * a.z);
  state_.q = {a.w * inv, a.x * inv, a.y * inv, a.z * inv};
}

void GyroAttitude::CorrectTilt(SpecificForce a, float dt_s) noexcept {
  const float norm = Length(a);
  if (!(norm > 0.f && std::abs(norm - state_.reference_g) < kNormToleranceG))
    return;

  // 将测得的上方向转到参考系，再与 +Z 叉乘。只沿水平轴纠偏。
  const auto [w, x, y, z] = state_.q;
  const float up_z = (2 * (x * z - w * y) * a.x + 2 * (y * z + w * x) * a.y +
                      (1 - 2 * (x * x + y * y)) * a.z) /
                     norm;
  if (up_z < kMinGravityCos) // 偏差超过 20°，可能存在明显平移加速度
    return;
  const float up_x = ((1 - 2 * (y * y + z * z)) * a.x +
                      2 * (x * y - w * z) * a.y + 2 * (x * z + w * y) * a.z) /
                     norm;
  const float up_y =
      (2 * (x * y + w * z) * a.x + (1 - 2 * (x * x + z * z)) * a.y +
       2 * (y * z - w * x) * a.z) /
      norm;

  // 小角度修正四元数在参考系左乘，不修改输出的实测去偏角速度。
  const float gain = 0.5f * dt_s / (kGravityTauS + dt_s);
  const float dx = gain * up_y, dy = -gain * up_x;
  const float inv = 1.f / std::sqrt(1.f + dx * dx + dy * dy);
  state_.q = {(w - dx * x - dy * y) * inv, (x + dx * w + dy * z) * inv,
              (y - dx * z + dy * w) * inv, (z + dx * y - dy * x) * inv};
  state_.gravity_used = true;
}

void GyroAttitude::UpdateEuler() noexcept {
  // 欧拉角只用于观察。俯仰接近 ±90° 时滚转和偏航不再唯一，四元数仍连续。
  const auto [w, x, y, z] = state_.q;
  const float sin_pitch = std::clamp(2.f * (w * y - z * x), -1.f, 1.f);
  state_.pitch_deg = std::asin(sin_pitch) / kRad;
  state_.euler_valid = std::abs(sin_pitch) < 0.999999f;
  if (state_.euler_valid) {
    state_.roll_deg =
        std::atan2(2.f * (w * x + y * z), 1.f - 2.f * (x * x + y * y)) / kRad;
    state_.yaw_deg =
        std::atan2(2.f * (w * z + x * y), 1.f - 2.f * (y * y + z * z)) / kRad;
  }
}
