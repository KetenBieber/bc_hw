/**
 * @file PIDController.hpp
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
#pragma once

// Parallel PID. Target and measurement use the same units and sign.
// Gains map error, error*seconds and measurement/seconds into output units.
class PIDController final {
public:
  struct Config {
    float kp, ki, kd;
    float output_limit;   // symmetric, positive
    float integral_limit; // absolute limit on the I contribution
    // Symmetric error half-width in input units. Zero disables the deadband.
    float deadband{0.f};
    // Zero disables separation. Above this absolute raw error (input units),
    // hold the integral history and output FF+P+D. Equality resumes PID.
    float integral_separation{0.f};
  };
  // Numeric fields use output units. Read in the same context as Update.
  struct Terms {
    float p, i, d;    // Actual contributions, including accepted integral only
    float ff;         // Signed feedforward supplied by the caller
    float request;    // FF + P + D + candidate I (after integral_limit)
    float unclamped;  // FF + P + D + accepted I, before output_limit
    float output;     // Final command
    bool integral_separated; // When true, i is zero and request is FF+P+D.
  };
  explicit constexpr PIDController(Config config) noexcept : config_(config) {}
  // Last successful update. Zero before the first sample and after Reset.
  // Example: if (pid.Update(target, measured, dt_s, u)) { auto t = pid.GetTerms(); }
  [[nodiscard]] Terms GetTerms() const noexcept { return terms_; }
  // Invalid input returns false, zeroes the command and preserves history.
  // The caller owns stale-sample detection and the actuator fallback.
  // Finite feedforward uses output units and shares the PID output limit.
  [[nodiscard]] bool Update(float target, float measurement, float dt_s,
                            float &output, float feedforward = 0.f) noexcept;
  void Reset() noexcept {
    terms_ = {};
    integral_ = 0;
    previous_ = 0;
    sampled_ = false;
  }

private:
  const Config config_;
  Terms terms_{};
  float integral_{0}; // Retained even while the I contribution is suppressed.
  float previous_{0};
  bool sampled_{false};
};
