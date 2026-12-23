#include "WheelPerformance.hpp"
#include "BoardConfig.hpp"

volatile std::uint32_t wheel_mode_request{kUseVehicleSetup};
volatile std::uint32_t wheel_perf_reset{};
WheelPerformance wheel_perf{};

void TimingUs::Add(std::uint32_t us) noexcept {
  // 200 Hz 连续运行约 249 天后重开窗口，防止分母回绕到 0。
  if (samples == UINT32_MAX)
    *this = {};
  last = us;
  if (!samples || us < min)
    min = us;
  if (us > max)
    max = us;
  total += us;
  ++samples;
  mean = static_cast<std::uint32_t>((total + samples / 2U) / samples);
}

void WheelPerformance::RecordMotor(std::uint32_t speed, std::uint32_t motor,
                                   std::uint32_t cycles_per_us) noexcept {
  if (speed_us.samples == UINT32_MAX)
    speed_cycles_total = motor_cycles_total = 0;
  speed_cycles = speed;
  motor_cycles = motor;
  speed_cycles_total += speed;
  motor_cycles_total += motor;
  speed_us.Add(speed / cycles_per_us);
  motor_us.Add(motor / cycles_per_us);
}

void WheelPerformance::Reset() noexcept {
  const auto active = mode;
  *this = {};
  mode = active;
}

// DWT 32 位模减，连续窗口需短于一次回绕。release 是第二路 DMA ISR
// 完成配对（直接 CNT 模式为 TIM3 回调），不含硬件请求到 ISR 的延迟。
void WheelPerformance::Complete(std::uint32_t release, std::uint32_t start,
                                std::uint32_t finish, std::uint32_t cycles_per_us) noexcept {
  constexpr auto period_us = 1000000U / Board::kUpdateHz;
  dispatch_us.Add((start - release) / cycles_per_us);
  if (response_us.samples) {
    const auto interval = (finish - previous_cycles_) / cycles_per_us;
    interval_us.Add(interval);
    const auto jitter = interval > period_us ? interval - period_us : period_us - interval;
    if (jitter > max_jitter_us)
      max_jitter_us = jitter;
  }
  previous_cycles_ = finish;
  response_us.Add((finish - release) / cycles_per_us);
  if (response_us.last >= period_us)
    ++deadline_misses;
}
