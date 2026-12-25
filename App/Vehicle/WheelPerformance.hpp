#pragma once
#include <cstdint>

// 每个指标独立计数。统计量只由 PendSV写入，单位为微秒。
struct TimingUs {
  std::uint32_t last{}, min{}, max{}, mean{}, samples{};
  std::uint64_t total{};
  void Add(std::uint32_t us) noexcept;
};

// SWD 入口。禁止根据统计值驱动控制。
struct WheelPerformance {
  std::uint32_t last_sequence{};
  TimingUs speed_us{}, motor_us{}, dispatch_us{}, response_us{}, interval_us{};
  std::uint32_t coalesced{}, deadline_misses{}, capture_errors{};
  std::uint32_t max_jitter_us{};
  // 单拍原始周期数用于比较不足 1 us 的差异。总周期数只累计成功的双轮块。
  std::uint32_t speed_cycles{}, motor_cycles{};
  std::uint64_t speed_cycles_total{}, motor_cycles_total{};
  void RecordMotor(std::uint32_t speed, std::uint32_t motor,
                   std::uint32_t cycles_per_us) noexcept;
  void Complete(std::uint32_t release, std::uint32_t start,
                std::uint32_t finish, std::uint32_t cycles_per_us) noexcept;
  void Reset() noexcept;

private:
  std::uint32_t previous_cycles_{};
};

// SWD 写 1 在下一拍清统计。
extern volatile std::uint32_t wheel_perf_reset;
extern WheelPerformance wheel_perf;
