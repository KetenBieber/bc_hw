#pragma once
#include "i2c.h"
#include <cstdint>

namespace Board {
inline constexpr auto &imu_bus = hi2c1;
inline constexpr std::uint8_t imu_address = 0x68;
inline constexpr std::uint32_t period_ms = 10;
} // namespace Board
