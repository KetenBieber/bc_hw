#include "SystemTick.h"
#include "imu_app.hpp"
#include "GyroEstimator.hpp"
#include "Hardware.hpp"

ImuData imu_data{};   // IMU 采集统计与最近一帧原始值
GyroEstimator gyro{}; // 六轴姿态估计（Fusion）
#ifdef BC_HW_IRQ_TIMING
ImuTiming imu_perf{};
#endif
namespace {

constexpr std::uint32_t kPowerUpMs = 101; // 额外 1 ms 覆盖 SysTick 量化
constexpr std::uint32_t kRetryMs = 1000;
constexpr std::uint32_t kMaxAttempts = 3;

// 前台独占 I²C 事务。pending 期间 active 始终对应当前读取的 DRDY。
std::uint32_t wait_start_ms{};
std::uint64_t read_start_us{};
bool pending{};

struct ReadyEvent {
  std::uint32_t sequence{}, timestamp_ms{};
#ifdef BC_HW_IRQ_TIMING
  std::uint32_t cycles{};
#endif
};
// ready 由 ISR 写入，active 记录前台上次消费到的位置。
// 两者 sequence 之差 = 尚未消费的 DRDY 边沿数，据此统计积压合并（coalesced）。
ReadyEvent ready{}, active{};

// PA12 上升沿（MPU6050 DRDY）中断只记录时刻和序号，前台读取传感器。
void DataReady() noexcept {
#ifdef BC_HW_IRQ_TIMING
  ready.cycles = Hardware::dwt.GetCycleCount();
#endif
  ready.timestamp_ms = GetMilliseconds();
  ++ready.sequence;
}

// 关中断快照 ready，保证 32 位序号与时间戳作为整体一致读取。
ReadyEvent ReadEvent() noexcept {
  const auto mask = __get_PRIMASK();
  __disable_irq();
  const auto event = ready;
  __set_PRIMASK(mask);
  return event;
}

// 返回 true 仅表示读到新帧。返回 false 时，pending 区分在途和已结束。
bool ReadFrame() noexcept {
  // 一次调度至多读取一帧。完成时刻不是芯片采样时刻，不能据此推断滤波延迟。
  if (!pending) {
    read_start_us = Hardware::dwt.GetTimelineMicroseconds();
    const auto start = Hardware::imu.BeginRead();
    pending = IsOk(start);
    if (!pending)
      imu_data.status = start;
  }
  if (pending && !Hardware::imu.TakeRead(imu_data.raw, imu_data.status))
    return false;
  pending = false;

  imu_data.timestamp_ms = GetMilliseconds();
  const auto end_us = Hardware::dwt.GetTimelineMicroseconds();
  imu_data.read_us = static_cast<std::uint32_t>(end_us - read_start_us);
  if (imu_data.read_us > imu_data.max_read_us)
    imu_data.max_read_us = imu_data.read_us;
  if (IsOk(imu_data.status)) {
    if (imu_data.samples)
      imu_data.interval_us = static_cast<std::uint32_t>(end_us - imu_data.last_ok_us);
    imu_data.last_ok_us = end_us;
    ++imu_data.samples;
  } else if (imu_data.status == BspStatus::Busy) {
    ++imu_data.busy;
  } else {
    imu_data.last_error = imu_data.status;
    ++imu_data.errors;
  }
  return IsOk(imu_data.status);
}

} // namespace

namespace ImuApp {
BspStatus Init() noexcept {
  const auto status = Hardware::InitImuInterrupt(DataReady);
  if (IsOk(status))
    wait_start_ms = GetMilliseconds();
  return status;
}

void Service() noexcept {
#ifdef BC_HW_IRQ_TIMING
  static std::uint32_t dispatch{};
#endif
  if (!imu_data.configured)
    return;

  if (!pending) { // 空闲时才接受新事件，DMA 在途则沿用当前事务
    const auto event = ReadEvent();
    const auto delta = event.sequence - active.sequence;
    if (!delta)
      return;
    imu_data.coalesced += delta - 1; // 只保留最新边沿，中间丢弃的计入 coalesced
    active = event;
#ifdef BC_HW_IRQ_TIMING
    dispatch = Hardware::dwt.GetCycleCount() - active.cycles;
    if (dispatch > imu_perf.max_dispatch)
      imu_perf.max_dispatch = dispatch;
#endif
  }

  const bool fresh = ReadFrame();
  if (pending)
    return; // DMA 尚未完成，下次再续
  if (!fresh) {
#ifdef BC_HW_IRQ_TIMING
    const auto response = Hardware::dwt.GetCycleCount() - active.cycles;
    if (response > imu_perf.max_failed_response)
      imu_perf.max_failed_response = response;
#endif
    if (imu_data.status != BspStatus::Busy)
      gyro.Invalidate(); // 读失败且非「暂无新帧」→ 姿态失效，仅供观测
    return;
  }

#ifdef BC_HW_IRQ_TIMING
  const auto previous = gyro.updates;
#endif
  gyro.Update(imu_data, active.sequence, active.timestamp_ms, Hardware::dwt);
#ifdef BC_HW_IRQ_TIMING
  if (gyro.updates != previous) { // 排除上电等待期
    const auto response = Hardware::dwt.GetCycleCount() - active.cycles;
    imu_perf.last = {active.sequence, dispatch, gyro.timing.last_elapsed,
                     gyro.timing.last_irq, response};
    if (imu_perf.last.response > imu_perf.slowest.response)
      imu_perf.slowest = imu_perf.last;
    ++imu_perf.updates;
  }
#endif
}

void Configure() noexcept {
  if (imu_data.configured)
    return;

  // 不忙等上电，不扫描地址。失败后分周期重试，耗尽后保留错误供调试。
  const auto delay_ms = imu_data.init_attempts ? kRetryMs : kPowerUpMs;
  if (imu_data.init_attempts >= kMaxAttempts ||
      GetMilliseconds() - wait_start_ms < delay_ms)
    return;
  ++imu_data.init_attempts;
  imu_data.status = Hardware::imu.Init(MPU6050<HardwareI2C>::Profile::DataReady500Hz);
  imu_data.configured = IsOk(imu_data.status);
  if (imu_data.configured) {
    imu_data.configured_ms = GetMilliseconds();
    active = ReadEvent(); // 丢弃配置完成前的边沿
  } else {
    wait_start_ms = GetMilliseconds();
    imu_data.last_error = imu_data.status;
    ++imu_data.errors;
  }
}

} // namespace ImuApp
