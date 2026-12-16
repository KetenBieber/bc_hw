#include "main_loop.h"
#include "BoardConfig.hpp"
#include "ImuSampler.hpp"

namespace {
DWTInterface dwt;
HardwareI2C bus{Board::imu_bus};
MPU6050<HardwareI2C> imu{bus, Board::imu_address};
ImuSampler sampler{imu};
std::uint32_t last_ms{};
} // namespace

BspStatus app_init_status{BspStatus::NotInitialized};
ImuData imu_data{};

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
  // 只验证设备配置和原始六轴数据，观察 imu_data。
  (void)sampler.Poll(dwt, imu_data);
}
