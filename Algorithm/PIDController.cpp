/**
 * @file PIDController.cpp
 * @author Keten (2863861004@qq.com)
 * @brief PID 控制器
 * @version 0.1
 * @date 2026-12-19
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#include "PIDController.hpp"
#include <algorithm>
#include <cmath>

bool PIDController::Update(float target, float measurement, float dt_s,
                           float &output, float feedforward) noexcept {
  output = 0;
  const auto &c = config_;
  if (!std::isfinite(dt_s) || dt_s <= 0 || !std::isfinite(c.output_limit) ||
      c.output_limit <= 0 || !std::isfinite(c.integral_limit) ||
      c.integral_limit < 0 || !std::isfinite(c.kd) ||
      !std::isfinite(c.deadband) || c.deadband < 0 ||
      !std::isfinite(c.integral_separation) || c.integral_separation < 0 ||
      !std::isfinite(c.ki))
    return false;

  const float raw_error = target - measurement;
  if (!std::isfinite(raw_error))
    return false;

  // Continuous error deadband for P and the integral increment only.
  const float error = raw_error > c.deadband ? raw_error - c.deadband
                    : raw_error < -c.deadband ? raw_error + c.deadband
                                              : 0.f;
  // Derivative on measurement avoids a kick when the target changes.
  const float derivative =
      sampled_ ? -c.kd * (measurement - previous_) / dt_s : 0.f;
  const float proportional = c.kp * error;
  // Reserve only the headroom left by the full non-integral command.
  const float base = proportional + derivative + feedforward;
  const bool separated = c.integral_separation > 0 &&
                         std::abs(raw_error) > c.integral_separation;
  const float delta = separated ? 0.f : c.ki * error * dt_s;
  if (!std::isfinite(base) || !std::isfinite(delta))
    return false;

  float integral = separated ? 0.f : integral_;
  const float candidate =
      std::clamp(integral + delta, -c.integral_limit, c.integral_limit);
  const float request = base + candidate;
  // Keep only the part of an integral step that fits before saturation.
  if (request > c.output_limit && delta > 0)
    integral = std::max(integral, c.output_limit - base);
  else if (request < -c.output_limit && delta < 0)
    integral = std::min(integral, -c.output_limit - base);
  else
    integral = candidate;
  const float unclamped = base + integral;
  output = std::clamp(unclamped, -c.output_limit, c.output_limit);
  if (!separated)
    integral_ = integral;
  terms_ = {proportional, integral, derivative, feedforward, request,
            unclamped, output, separated};
  previous_ = measurement;
  sampled_ = true;
  return true;
}
