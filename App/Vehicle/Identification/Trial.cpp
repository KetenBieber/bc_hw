#include "Trial.hpp"
#include <cmath>

namespace MotorId {

static bool IsZero(const Segment &s) noexcept {
  return s.bias_v == 0 && s.amplitude_v == 0;
}

bool Trial::ValidPlan() const noexcept {
  const auto &c = settings_;
  if (!plan_ || length_ < 3 ||
      c.period_us <= c.tolerance_us || c.period_us > UINT32_MAX - c.tolerance_us ||
      !(c.min_vm_v > 0 && c.min_vm_v < c.max_vm_v) || !std::isfinite(c.max_vm_v) ||
      !c.max_permille || c.max_permille > 1000 ||
      !IsZero(plan_[0]) || !IsZero(plan_[length_ - 1]))
    return false;

  const auto longest_us = c.period_us + c.tolerance_us;
  std::uint64_t ticks = 0;
  for (std::size_t i = 0; i < length_; ++i) {
    const auto &s = plan_[i];
    ticks += s.ticks;
    if (!s.ticks || ticks > UINT32_MAX / longest_us)
      return false;
    const float peak = std::abs(s.bias_v) + std::abs(s.amplitude_v);
    if (!(peak <= c.min_vm_v * (c.max_permille / 1000.f)))
      return false;
    if (s.amplitude_v != 0 && !(s.start_hz > 0 && s.end_hz > 0 &&
        s.start_hz < 500000.f / c.period_us && s.end_hz < 500000.f / c.period_us))
      return false;
  }
  return true;
}

bool Trial::Begin(Settings settings, const Segment *plan, std::size_t length) noexcept {
  if (state_ == State::Running)
    return false;
  *this = Trial{};
  settings_ = settings;
  plan_ = plan;
  length_ = length;
  if (!ValidPlan())
    return Fail(Error::Plan);
  state_ = State::Running;
  return true;
}

bool Trial::CheckTime(std::uint32_t us) noexcept {
  if (index_ == 0 && tick_ == 0)
    start_us_ = us;
  else {
    const auto dt = us - last_us_;
    if (dt < settings_.period_us - settings_.tolerance_us ||
        dt > settings_.period_us + settings_.tolerance_us)
      return Fail(Error::Timing);
  }
  last_us_ = us;
  return true;
}

bool Trial::CheckCount(std::int64_t count, std::int32_t &relative) noexcept {
  if (index_ == 0 && tick_ == 0)
    origin_ = count;
  if ((index_ == 0 || (index_ == 1 && tick_ == 0)) && count != origin_)
    return Fail(Error::Moving);
  const auto a = static_cast<std::uint64_t>(count);
  const auto b = static_cast<std::uint64_t>(origin_);
  const auto magnitude = count >= origin_ ? a - b : b - a;
  if (magnitude > INT32_MAX)
    return Fail(Error::Range);
  relative = static_cast<std::int32_t>(magnitude);
  if (count < origin_)
    relative = -relative;
  return true;
}

float Trial::RequestedVoltage() const noexcept {
  const auto &s = plan_[index_];
  if (s.amplitude_v == 0)
    return s.bias_v;
  // 离散激励按计划节拍生成，拟合时使用每行的实际时间。
  constexpr float two_pi = 6.28318530718f;
  const float t = tick_ * settings_.period_us * 1e-6f;
  const float fraction = static_cast<float>(tick_) / s.ticks;
  const float cycles = t * (s.start_hz + 0.5f * (s.end_hz - s.start_hz) * fraction);
  return s.bias_v + s.amplitude_v * std::sin(two_pi * cycles);
}

bool Trial::ComputeDuty(float request, std::uint16_t adc, std::int16_t &duty) noexcept {
  if (adc == 0 || adc >= 4095)
    return Fail(Error::Adc);
  const float vm = SupplyVolts(adc);
  if (vm < settings_.min_vm_v || vm > settings_.max_vm_v)
    return Fail(Error::Supply);
  const float rounded = std::round(1000.f * request / vm);
  if (!(std::abs(rounded) <= settings_.max_permille))
    return Fail(Error::Range);
  duty = static_cast<std::int16_t>(rounded);
  return true;
}

void Trial::Advance() noexcept {
  if (++tick_ == plan_[index_].ticks) {
    tick_ = 0;
    ++index_;
  }
}

bool Trial::Step(std::uint32_t us, std::int64_t count, std::uint16_t adc,
                 std::int16_t &duty_permille) noexcept {
  duty_permille = 0;
  if (state_ != State::Running)
    return false;
  std::int32_t relative{};
  if (!CheckTime(us) || !CheckCount(count, relative))
    return false;

  const bool terminal = index_ == length_;
  const float request = terminal ? 0.f : RequestedVoltage();
  if (!ComputeDuty(request, adc, duty_permille))
    return false;
  relative_ = relative;
  if (terminal)
    state_ = State::Done;
  else
    Advance();
  return true;
}

bool Trial::Fail(Error reason) noexcept {
  error_ = reason;
  state_ = State::Fault;
  return false;
}

void Trial::Abort(Error reason) noexcept {
  if (reason != Error::None)
    Fail(reason);
}

} // namespace MotorId
