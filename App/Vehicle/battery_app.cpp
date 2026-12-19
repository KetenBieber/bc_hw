#include "battery_app.hpp"
#include "Hardware.hpp"

volatile std::uint16_t battery_code{};

void BatteryApp::Sample() noexcept {
  std::uint16_t value{};
  battery_code = Hardware::battery.Poll(value) ? value : 0;
}
