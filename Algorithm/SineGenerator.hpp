/**
 * @file SineGenerator.hpp
 * @author Keten (2863861004@qq.com)
 * @brief 正弦发生器
 * @version 0.1
 * @date 2026-12-21
 *
 * @copyright Copyright (c) 2026
 *
 */
#pragma once

#include <cmath>

// Signed command in the caller's units. No clock or actuator dependencies.
class SineGenerator final {
public:
  struct Config {
    float amplitude;    // Nonnegative peak excursion, not peak-to-peak
    float frequency_hz; // Nonnegative cycles per second
    float offset{0.f};  // Same units as amplitude
    float initial_phase_rad{0.f};
  };

  explicit SineGenerator(Config config) noexcept : config_(config) { Reset(); }

  void Reset() noexcept {
    phase_rad_ = std::isfinite(config_.initial_phase_rad)
                     ? std::remainder(config_.initial_phase_rad, kTwoPi)
                     : config_.initial_phase_rad;
  }

  // Advance by elapsed seconds, then sample. Pass zero to read without
  // advancing. Invalid data returns false with zero output and leaves the phase
  // unchanged.
  [[nodiscard]] bool Update(float dt_s, float &output) noexcept {
    output = 0.f;
    if (!std::isfinite(dt_s) || dt_s < 0 || !std::isfinite(phase_rad_) ||
        !std::isfinite(config_.amplitude) || config_.amplitude < 0 ||
        !std::isfinite(config_.frequency_hz) || config_.frequency_hz < 0 ||
        !std::isfinite(config_.offset))
      return false;

    const float cycles = config_.frequency_hz * dt_s;
    if (!std::isfinite(cycles))
      return false;
    // Discard whole periods before adding the increment to the stored phase.
    const float step = cycles - std::floor(cycles);
    float next = phase_rad_ + kTwoPi * step;
    if (next > kTwoPi * 0.5f)
      next -= kTwoPi;
    const float value = config_.offset + config_.amplitude * std::sin(next);
    if (!std::isfinite(value))
      return false;
    phase_rad_ = next;
    output = value;
    return true;
  }

private:
  static constexpr float kTwoPi = 6.28318530718f;
  const Config config_;
  float phase_rad_{};
};
