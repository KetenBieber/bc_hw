#pragma once
#include "BspStatus.hpp"
#include "stm32f1xx_hal.h"

[[nodiscard]] inline BspStatus
FromHalStatus(HAL_StatusTypeDef status) noexcept {
  switch (status) {
  case HAL_OK:
    return BspStatus::Ok;
  case HAL_BUSY:
    return BspStatus::Busy;
  case HAL_TIMEOUT:
    return BspStatus::Timeout;
  case HAL_ERROR:
  default:
    return BspStatus::HardwareError;
  }
}
