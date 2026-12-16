#pragma once

// Parallel PID. Target and measurement use the same units and sign.
// Gains map error, error*seconds and measurement/seconds into output units.
class PIDController final {
public:
  struct Config {
    float kp, ki, kd;
    float output_limit;   // symmetric, positive
    float integral_limit; // absolute limit on the I contribution
  };
  explicit constexpr PIDController(Config config) noexcept : config_(config) {}
  // Invalid input returns false, zeroes the command and preserves history.
  // The caller owns stale-sample detection and the actuator fallback.
  [[nodiscard]] bool Update(float target, float measurement, float dt_s,
                            float &output) noexcept;
  void Reset() noexcept {
    integral_ = 0;
    previous_ = 0;
    sampled_ = false;
  }

private:
  const Config config_;
  float integral_{0}, previous_{0};
  bool sampled_{false};
};
