/**
 * @file main_loop.cpp
 * @author Keten (2863861004@qq.com)
 * @brief 主任务
 * @version 0.1
 * @date 2026-08-06
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#include "main_loop.h"
#include "GyroEstimator.hpp"
#include "Hardware.hpp"
#include "TimerInterface.hpp"
#include "main.h"
#include <atomic>

ImuData imu_data{};
GyroEstimator gyro{};

namespace {
ImuSampler sampler{Hardware::imu};
std::atomic<bool> sample_due{false};
static_assert(std::atomic<bool>::is_always_lock_free);

void PollImu() noexcept {
  const bool fresh = sampler.Poll(Hardware::dwt, imu_data);
  if (!sampler.Pending())
    gyro.Update(imu_data, fresh, Hardware::dwt);
}

void ControlTick(void *) noexcept {
  // TIM3 每 5 ms 进一次中断，每两次通知主循环采样。
  // TIM2、TIM4 始终在硬件计数，不需要在这里逐个处理编码器脉冲。
  static bool half_period = false;
  half_period = !half_period;
  if (!half_period) {
    sample_due.store(true, std::memory_order_relaxed);
#if !defined(DEBUG)
    __SEV(); // 即使中断发生在 exchange 和 WFE 之间，事件也会保留。
#endif
  }
}
} // namespace

TimerInterface control_timer{&Board::control_timer, ControlTick, nullptr};

// Preserved for the debugger if Error_Handler stops the system.
volatile BspStatus app_init_status = BspStatus::NotInitialized;

extern "C" void appInit(void) {
  auto check = [](BspStatus status) noexcept {
    app_init_status = status;
    return IsOk(status);
  };
  // Validate before starting interrupts. DWT uses HAL's configured HCLK.
  if (!check(control_timer.ValidateUpdateRate(Board::update_hz)) ||
      !check(Hardware::dwt.Init()) || !check(Hardware::bus.Init()) ||
      !check(Hardware::motor_pwm.Init()) || !check(Hardware::left_in1.Init()) ||
      !check(Hardware::left_in2.Init()) || !check(Hardware::right_in1.Init()) ||
      !check(Hardware::right_in2.Init()) || !check(Hardware::left_encoder.Init()) ||
      !check(Hardware::right_encoder.Init()) || !check(control_timer.Init()) ||
      !check(Hardware::motor_pwm.SetDutyPermille(Board::left_pwm, 0)) ||
      !check(Hardware::motor_pwm.SetDutyPermille(Board::right_pwm, 0)) ||
      !check(Hardware::left_encoder.Start()) || !check(Hardware::right_encoder.Start()) ||
      !check(Hardware::motor_pwm.Start(Board::left_pwm)) ||
      !check(Hardware::motor_pwm.Start(Board::right_pwm)) ||
      !check(Hardware::left_driver.Init()) || !check(Hardware::right_driver.Init()) ||
      !check(control_timer.Start())) {
    Error_Handler();
    return;
  }
  sampler.Begin();
}

WheelFeedback left_wheel{}, right_wheel{};
std::int64_t count_left = 0;
std::int64_t count_right = 0;

extern "C" void appLoop(void) {

  // DMA 完成事件可单独唤醒前台，不能等下一次 10 ms 调度才交付。
  if (sampler.Pending()) {
    PollImu();
  }
  if (!sample_due.exchange(false, std::memory_order_relaxed)) {
#if !defined(DEBUG)
    // Debug 保持内核运行，便于通过 SWD 实时观察变量。
    __WFE();
#endif
    return;
  }
  (void)Hardware::dwt.GetCycleCount64(); // 在 CYCCNT 回绕前维护高位
  // 两轮共用同一时标。用连续计数测速，避免 SetZero 改变速度差分。
  const auto now = HAL_GetTick();
  left_wheel.Update(Hardware::left_encoder.GetAbsoluteCount(), now, Board::left_feedback);
  right_wheel.Update(Hardware::right_encoder.GetAbsoluteCount(), now, Board::right_feedback);
  // 保留旧 Watch 名称，统一为车体向前为正。
  count_left = left_wheel.forward_count;
  count_right = right_wheel.forward_count;

  if (!sampler.Pending()) {
    PollImu();
  }
}
