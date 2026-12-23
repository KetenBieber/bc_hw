/**
 * @file battery_app.cpp
 * @author Keten (2863861004@qq.com)
 * @brief 电池电压读取
 * @version 0.1
 * @date 2026-12-21
 *
 * @copyright Copyright (c) 2026
 *
 */
#include "battery_app.hpp"
#include "Hardware.hpp"

volatile std::uint16_t battery_code{};

void BatteryApp::Sample() noexcept {
  std::uint16_t value{};
  battery_code = Hardware::battery.Poll(value) ? value : 0;
}
