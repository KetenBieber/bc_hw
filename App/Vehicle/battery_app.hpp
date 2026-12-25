#pragma once
#include "Hardware.hpp"

inline volatile std::uint16_t battery_code{};

namespace BatteryApp {
inline void Sample() noexcept {
  std::uint16_t value{};
  battery_code = Hardware::battery.Poll(value) ? value : 0;
}
} // namespace BatteryApp
