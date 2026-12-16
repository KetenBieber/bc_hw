#pragma once

#include <cstdint>

/** Common result type exposed by BSP runtime interfaces. */
enum class BspStatus : std::uint8_t {
  Ok = 0U,
  InvalidArgument,
  InvalidConfiguration,
  NotInitialized,
  ResourceConflict,
  Busy,
  Timeout,
  HardwareError,
  NoAck,
  DeviceMismatch,
};

[[nodiscard]] constexpr bool IsOk(BspStatus status) noexcept {
  return status == BspStatus::Ok;
}
