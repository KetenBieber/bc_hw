#include "GyroAttitude.hpp"
#include <algorithm>
#include <cmath>

// 示例自带算法副本，使用独立命名空间，避免与接收工程的同名实现冲突。
namespace GyroDemo {
namespace {
constexpr float kRad = 0.01745329252f;
constexpr float kRangeDps = 249.9f; // ±250 °/s 档，接近剪切时不再相信积分
// 本板静止时 X 轴约 7.4 °/s。绝对值只排除明显转动，稳定性另看首帧差。
constexpr float kMaxStartupRateDps = 10.f;
constexpr float kStillChangeDps = 1.f;

bool Within(GyroAttitude::Rates v, float limit) noexcept {
  return std::abs(v.x) < limit && std::abs(v.y) < limit &&
         std::abs(v.z) < limit;
}
} // namespace

void GyroAttitude::Calibrate(Rates v) noexcept {
  // 只能排除明显运动，匀速慢转与零偏在纯陀螺数据中无法区分。
  if (!state_.calibration_samples)
    first_ = v;
  if (!Within(v, kMaxStartupRateDps) ||
      !Within({v.x - first_.x, v.y - first_.y, v.z - first_.z},
              kStillChangeDps)) {
    Reset();
    return;
  }
  sum_.x += v.x;
  sum_.y += v.y;
  sum_.z += v.z;
  if (++state_.calibration_samples == kCalibrationSamples) {
    constexpr float n = kCalibrationSamples;
    state_.bias_dps = {sum_.x / n, sum_.y / n, sum_.z / n};
    state_.phase = Phase::Tracking;
    state_.euler_valid = true;
  }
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
  if (!std::isfinite(elapsed_s) || elapsed_s < 0.f)
    Interrupt(Phase::InvalidInput);
  else if (elapsed_s > kMaxDtS)
    Interrupt(Phase::Gap);
}

void GyroAttitude::Update(Rates v, float dt_s) noexcept {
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
    Calibrate(v);
  } else if (state_.phase == Phase::Tracking) {
    const auto b = state_.bias_dps;
    state_.rate_dps = {v.x - b.x, v.y - b.y, v.z - b.z};
    Integrate(dt_s);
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
} // namespace GyroDemo
