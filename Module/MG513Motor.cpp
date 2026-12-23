#include "MG513Motor.hpp"

BspStatus MG513Motor::Init() noexcept {
  if (!state_.Ready() || !driver_.IsReady())
    return BspStatus::NotInitialized;
  initialized_ = true;
  return BspStatus::Ok;
}

BspStatus MG513Motor::SetDrive(std::int16_t permille) noexcept {
  if (!initialized_ || (permille && !state_.Ready()))
    return BspStatus::NotInitialized;
  if (permille < -1000 || permille > 1000)
    return BspStatus::InvalidArgument;
  return driver_.SetDrive(reverse_drive_ ? -permille : permille);
}
