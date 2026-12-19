#include "TB6612.hpp"

BspStatus TB6612::Init() noexcept {
  if (&in1_ == &in2_)
    return BspStatus::InvalidConfiguration;
  if (!pwm_.IsRunning(channel_) || !in1_.IsOutput() || !in2_.IsOutput())
    return BspStatus::NotInitialized;
  if (ready_)
    return BspStatus::Ok;
  const auto binding = pwm_.BindChannel(channel_, this);
  if (!IsOk(binding))
    return binding;
  ready_ = true;
  const auto status = SetDrive(0);
  ready_ = IsOk(status);
  if (!ready_)
    pwm_.UnbindChannel(channel_, this);
  return status;
}

BspStatus TB6612::SetDrive(std::int16_t permille) noexcept {
  if (!IsReady())
    return BspStatus::NotInitialized;
  if (permille < -1000 || permille > 1000)
    return BspStatus::InvalidArgument;
  const auto status =
      pwm_.SetDutyPermille(channel_, permille < 0 ? -permille : permille);
  if (!IsOk(status))
    return status;
  if (permille == 0)
    return BspStatus::Ok;
  // 先拉低非目标方向，再置目标方向。直接换向无需额外的零命令。
  auto &inactive = permille > 0 ? in2_ : in1_;
  auto &active = permille > 0 ? in1_ : in2_;
  const auto first = inactive.Write(false);
  if (!IsOk(first))
    return first;
  return active.Write(true);
}
