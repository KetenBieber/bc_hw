#include "ImuSampler.hpp"

namespace {
constexpr std::uint32_t kPowerUpMs = 101; // 额外 1 ms 覆盖 HAL tick 量化
constexpr std::uint32_t kRetryMs = 1000;
constexpr std::uint32_t kMaxAttempts = 3;
} // namespace

void ImuSampler::Begin() noexcept { wait_start_ms_ = HAL_GetTick(); }

bool ImuSampler::Poll(DWTInterface &clock, ImuData &data) noexcept {
  if (!data.configured) {
    // 不忙等上电，不扫描地址。失败后分周期重试，耗尽后保留错误供调试。
    const auto delay = data.init_attempts ? kRetryMs : kPowerUpMs;
    if (data.init_attempts >= kMaxAttempts ||
        HAL_GetTick() - wait_start_ms_ < delay)
      return false;
    ++data.init_attempts;
    data.status = sensor_.Init(MPU6050<HardwareI2C>::Profile::DataReady500Hz);
    data.configured = IsOk(data.status);
    if (data.configured) {
      data.configured_ms = HAL_GetTick();
    } else {
      wait_start_ms_ = HAL_GetTick();
      data.last_error = data.status;
      ++data.errors;
    }
    return false;
  }

  // 一次调度至多读取一帧。完成时刻不是芯片采样时刻，不能据此推断滤波延迟。
  if (!pending_) {
    begin_us_ = clock.GetTimelineMicroseconds();
    const auto start = sensor_.BeginRead();
    pending_ = IsOk(start);
    if (!pending_)
      data.status = start;
  }
  if (pending_ && !sensor_.TakeRead(data.raw, data.status))
    return false;
  pending_ = false;
  data.timestamp_ms = HAL_GetTick();
  const auto end = clock.GetTimelineMicroseconds();
  data.read_us = static_cast<std::uint32_t>(end - begin_us_);
  if (data.read_us > data.max_read_us)
    data.max_read_us = data.read_us;
  if (IsOk(data.status)) {
    if (data.samples)
      data.interval_us = static_cast<std::uint32_t>(end - data.last_ok_us);
    data.last_ok_us = end;
    ++data.samples;
  } else if (data.status == BspStatus::Busy) {
    ++data.busy;
  } else {
    data.last_error = data.status;
    ++data.errors;
  }
  return IsOk(data.status);
}
