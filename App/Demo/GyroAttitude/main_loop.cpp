#include "main_loop.h"
#include "BoardConfig.hpp"
#include "ImuSampler.hpp"
#include "GyroEstimator.hpp"

namespace {
DWTInterface dwt;
HardwareI2C bus{Board::imu_bus};
MPU6050<HardwareI2C> imu{bus, Board::imu_address};
ImuSampler sampler{imu};
std::uint32_t last_ms{};
} // namespace

BspStatus app_init_status{BspStatus::NotInitialized};
ImuData imu_data{};
GyroEstimator gyro{};

extern "C" void appInit(void) {
  app_init_status = dwt.Init();
  if (IsOk(app_init_status))
    app_init_status = bus.Init();
  if (IsOk(app_init_status))
    sampler.Begin();
}

extern "C" void appLoop(void) {
  const auto now = HAL_GetTick();
  if (!IsOk(app_init_status) || now - last_ms < Board::period_ms)
    return;
  last_ms = now;
  const bool fresh = sampler.Poll(dwt, imu_data);
  gyro.Update(imu_data, fresh, dwt);
}
