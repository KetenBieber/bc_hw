#pragma once
#include "PIDController.hpp"
#include <cmath>
#include <cstdint>

// 单轮线性前馈与 PID。目标与反馈均为输出轴 rpm，前进为正。
class WheelSpeedController final {
public:
  struct Config {
    PIDController::Config pid; // 输出与积分贡献单位为千分比
    float limit_rpm;           // 正的目标幅值上限
    float kv_permille_per_rpm{0.f}; // 有限非负，零关闭速度前馈
  };

  explicit constexpr WheelSpeedController(Config config) noexcept
      : pid_(config.pid), limit_rpm_(config.limit_rpm),
        kv_permille_per_rpm_(config.kv_permille_per_rpm),
        valid_output_(config.pid.output_limit > 0 && config.pid.output_limit <= 1000) {}

  void Reset() noexcept { pid_.Reset(); }
  // 最近成功一拍的各项贡献，单位为千分比，尚未取整。
  [[nodiscard]] PIDController::Terms GetTerms() const noexcept {
    return pid_.GetTerms();
  }

  bool AcceptsTarget(float target_rpm) const noexcept {
    return valid_output_ && std::isfinite(kv_permille_per_rpm_) &&
           kv_permille_per_rpm_ >= 0 && std::isfinite(limit_rpm_) && limit_rpm_ > 0 &&
           std::isfinite(target_rpm) && std::abs(target_rpm) <= limit_rpm_ + 0.01f;
  }

  // dt_s 为相邻控制拍间隔（秒，正值）。失败输出零，调用方负责停轮。
  [[nodiscard]] bool Update(float target_rpm, float measured_rpm, float dt_s,
                            std::int16_t &duty_permille) noexcept {
    duty_permille = 0;
    float duty{};
    if (!AcceptsTarget(target_rpm) ||
        !pid_.Update(target_rpm, measured_rpm, dt_s, duty,
                     kv_permille_per_rpm_ * target_rpm))
      return false;
    duty_permille = static_cast<std::int16_t>(std::round(duty));
    return true;
  }

private:
  PIDController pid_;
  float limit_rpm_;
  float kv_permille_per_rpm_;
  bool valid_output_;
};
