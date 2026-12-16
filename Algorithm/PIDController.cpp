#include "PIDController.hpp"
#include <algorithm>
#include <cmath>

bool PIDController::Update(float target, float measurement, float dt_s,
                           float &output) noexcept {
  output = 0;
  const auto &c = config_;
  if (!std::isfinite(dt_s) || dt_s <= 0 || !std::isfinite(c.output_limit) ||
      c.output_limit <= 0 || !std::isfinite(c.integral_limit) ||
      c.integral_limit < 0 || !std::isfinite(c.kd))
    return false;

  const float error = target - measurement;
  // Derivative on measurement avoids a kick when the target changes.
  const float derivative =
      sampled_ ? -c.kd * (measurement - previous_) / dt_s : 0.f;
  const float pd = c.kp * error + derivative;
  const float delta = c.ki * error * dt_s;
  if (!std::isfinite(pd) || !std::isfinite(delta))
    return false;

  const float candidate =
      std::clamp(integral_ + delta, -c.integral_limit, c.integral_limit);
  const float request = pd + candidate;
  // Keep only the part of an integral step that fits before saturation.
  if (request > c.output_limit && delta > 0)
    integral_ = std::max(integral_, c.output_limit - pd);
  else if (request < -c.output_limit && delta < 0)
    integral_ = std::min(integral_, -c.output_limit - pd);
  else
    integral_ = candidate;
  output = std::clamp(pd + integral_, -c.output_limit, c.output_limit);
  previous_ = measurement;
  sampled_ = true;
  return true;
}
