#include "VehicleBench.hpp"
#include "Hardware.hpp"

namespace MotorId {

namespace Scope {
volatile std::uint32_t elapsed_us{};
volatile std::int32_t encoder_count{};
volatile float supply_voltage{};
volatile std::int16_t duty_permille{};
volatile float speed_rpm{};

static void Publish(const Trial &trial, std::uint16_t adc, std::int16_t duty, float rpm) noexcept {
  const auto us = trial.ElapsedUs();
  speed_rpm = rpm;
  encoder_count = trial.Count();
  supply_voltage = SupplyVolts(adc);
  duty_permille = duty;
  elapsed_us = us;
}
} // namespace Scope

bool VehicleBench::StopBoth() noexcept {
  const auto left = Hardware::left_motor.SetDrive(0);
  const auto right = Hardware::right_motor.SetDrive(0);
  if (IsOk(left) && IsOk(right)) {
    Scope::duty_permille = 0;
    return true;
  }
  (void)Hardware::motor_pwm.Stop(Board::kLeftPwm);
  (void)Hardware::motor_pwm.Stop(Board::kRightPwm);
  trial_.Abort(Error::Stop);
  return false;
}

bool VehicleBench::Begin(Wheel wheel, Settings settings, const Segment *plan,
                         std::size_t length) noexcept {
  if (trial_.Status() == State::Running) {
    (void)Cancel();
    return false;
  }
  if (!StopBoth())
    return false;
  if ((wheel != Wheel::Left && wheel != Wheel::Right) ||
      !Hardware::dwt.IsInitialized() || !Hardware::left_encoder.IsRunning() || !Hardware::right_encoder.IsRunning()) {
    trial_.Abort(Error::Plan);
    return false;
  }
  sampled_ = false;
  wheel_ = wheel;
  return trial_.Begin(settings, plan, length);
}

bool VehicleBench::WriteDrive(std::int16_t duty) noexcept {
  auto &motor = wheel_ == Wheel::Left ? Hardware::left_motor : Hardware::right_motor;
  if (IsOk(motor.SetDrive(duty)))
    return true;
  trial_.Abort(Error::Drive);
  StopBoth();
  return false;
}

bool VehicleBench::Tick() noexcept {
  if (trial_.Status() != State::Running)
    return false;
  std::uint16_t adc{};
  if (!Hardware::battery.Poll(adc)) {
    trial_.Abort(Error::Adc);
    StopBoth();
    return false;
  }
  const auto us = static_cast<std::uint32_t>(Hardware::dwt.GetTimelineMicroseconds());
  auto &sensor = wheel_ == Wheel::Left ? Hardware::left_sensor : Hardware::right_sensor;
  const auto status = sampled_ ? sensor.Update((us - previous_us_) * 1e-6f)
                               : sensor.RebaseSpeed();
  if (!IsOk(status)) {
    trial_.Abort(Error::Timing);
    StopBoth();
    return false;
  }
  previous_us_ = us;
  sampled_ = true;
  const auto count = sensor.Count();
  std::int16_t duty{};
  if (!trial_.Step(us, count, adc, duty)) {
    StopBoth();
    return false;
  }
  if (!(trial_.Status() == State::Done ? StopBoth() : WriteDrive(duty)))
    return false;
  Scope::Publish(trial_, adc, duty, sensor.SpeedRpm());
  return true;
}

bool VehicleBench::Cancel() noexcept {
  if (trial_.Status() == State::Running)
    trial_.Abort();
  return StopBoth();
}

} // namespace MotorId
