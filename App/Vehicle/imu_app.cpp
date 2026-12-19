#include "imu_app.hpp"
#include "GyroEstimator.hpp"
#include "Hardware.hpp"

ImuData imu_data{};   // IMU 采集统计与最近一帧原始值
GyroEstimator gyro{}; // 六轴姿态估计（Fusion）
namespace {

ImuSampler sampler{Hardware::imu};

struct ReadyEvent {
  std::uint32_t sequence{}, timestamp_ms{};
};
// ready 由 ISR 写入，active 记录前台上次消费到的位置。
// 两者 sequence 之差 = 尚未消费的 DRDY 边沿数，据此统计积压合并（coalesced）。
ReadyEvent ready{}, active{};

// PA12 上升沿（MPU6050 DRDY）中断：仅记录事件时刻并唤醒前台，不在此读传感器。
void DataReady() noexcept {
  ready.timestamp_ms = HAL_GetTick();
  ++ready.sequence;
  __SEV();
}

// 关中断快照 ready，保证 32 位序号与时间戳作为整体一致读取。
ReadyEvent ReadEvent() noexcept {
  const auto mask = __get_PRIMASK();
  __disable_irq();
  const auto event = ready;
  __set_PRIMASK(mask);
  return event;
}

} // namespace

namespace ImuApp {
BspStatus Init() noexcept {
  const auto status = Hardware::InitImuInterrupt(DataReady);
  if (IsOk(status))
    sampler.Begin();
  return status;
}

bool Service() noexcept {
  if (!imu_data.configured)
    return false;           // 未配置时由 Configure 推进初始化
  if (!sampler.Pending()) { // 空闲时才接受新事件，DMA 在途则沿用当前事务
    const auto event = ReadEvent();
    const auto delta = event.sequence - active.sequence;
    if (!delta)
      return false;                  // 无新事件，无事可做
    imu_data.coalesced += delta - 1; // 只保留最新边沿，中间丢弃的计入 coalesced
    active = event;
  }
  const bool fresh = sampler.Poll(Hardware::dwt, imu_data);
  if (sampler.Pending())
    return false; // DMA 尚未完成，下次再续
  if (fresh)
    gyro.Update(imu_data, active.sequence, active.timestamp_ms, Hardware::dwt);
  else if (imu_data.status != BspStatus::Busy)
    gyro.Invalidate(); // 读失败且非「暂无新帧」→ 姿态失效，仅供观测
  return true;
}

void Configure() noexcept {
  if (!imu_data.configured) {
    (void)sampler.Poll(Hardware::dwt, imu_data);
    // 配置成功瞬间丢弃 MCU 复位前传感器已发出的旧 DRDY 边沿，避免误当新帧。
    if (imu_data.configured)
      active = ReadEvent();
  }
}

} // namespace ImuApp
