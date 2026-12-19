/**
 * @file motor_app.cpp
 * @author Keten (2863861004@qq.com)
 * @brief 双轮采样、滤波与速度闭环
 * @version 0.1
 * @date 2026-12-19
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */

#include "motor_app.hpp"
#include "Hardware.hpp"
#include "MovingAverage.hpp"
#include "SineGenerator.hpp"
#include "WheelSpeedController.hpp"
#include <cstdint>
#include <iterator>

// 保留 SWD 观测名。前台代码通过 SetTargets 一次提交两轮目标。
volatile float target_left_rpm{};
volatile float target_right_rpm{};

namespace {
MovingAverage<4> left_filter, right_filter;
WheelSpeedController left_speed{Board::kleftSpeed},
    right_speed{Board::krightSpeed};
std::uint32_t previous_sample_us{};
bool sampled{};

void StopWheels() noexcept {
  sampled = false;
  left_filter.Reset();
  right_filter.Reset();
  left_speed.Reset();
  right_speed.Reset();
  const auto left = Hardware::left_motor.SetDrive(0);
  const auto right = Hardware::right_motor.SetDrive(0);
  if (!IsOk(left) || !IsOk(right)) {
    (void)Hardware::motor_pwm.Stop(Board::kLeftPwm);
    (void)Hardware::motor_pwm.Stop(Board::kRightPwm);
  }
}
} // namespace

void MotorApp::SetTargets(float left_rpm, float right_rpm) noexcept {
  target_left_rpm = left_rpm;
  target_right_rpm = right_rpm;
}

// 真机响应收集

// 实际采集时间戳
// 左轮目标速度
// 右轮下发目标速度
// 左轮编码器反馈速度
// 右轮编码器反馈速度
// 左轮编码器原始计数
// 右轮编码器原始计数

// 多幅值阶跃响应
float ep01[15] = {0.f, 30.f,  0.f, 60.f,  0.f, 100.f, 0.f, 150.f,
                  0.f, 200.f, 0.f, 250.f, 0.f, 280.f, 0.f};
float ep01_time[2] = {1.f, 2.f};
// 低速响应

float ep02[13] = {0.f,  5.f,  10.f, 15.f, 20.f, 25.f, 30.f,
                  25.f, 20.f, 15.f, 10.f, 5.f,  0.f};
float ep02_time[1] = {1.0};

// 非零速度阶跃
float ep03[11] = {0.f,   100.f, 110.f, 100.f, 130.f, 100.f,
                  150.f, 100.f, 200.f, 100.f, 0.f};
float ep03_time[1] = {1.0};

// 正反转响应
float ep04[15] = {0.f,  30.f, -30.f, 30.f,  0.f,    0.f,   60.f, -60.f,
                  60.f, 0.f,  0.f,   100.f, -100.f, 100.f, 0.f};
float ep04_time[1] = {1.0};

// 不同频率响应
float ep05_freq[7] = {0.5, 1.f, 2.f, 3.f, 5.f, 8.f, 10.f};
float ep05_amp = 30.f;

// 调试器通过 SWD 写入。0 或无效编号给零目标，1～5 手动选组。
volatile std::uint32_t ep_select{};

void ep_set_target() noexcept {

  // 每段按下标循环使用本组的维持时间（秒），ep01 为 1、2 秒交替。
  struct StepPlan {
    const float *rpm;
    std::size_t count;
    const float *seconds;
    std::size_t time_count;
  };
  static constexpr StepPlan plans[] = {
      {ep01, std::size(ep01), ep01_time, std::size(ep01_time)},
      {ep02, std::size(ep02), ep02_time, std::size(ep02_time)},
      {ep03, std::size(ep03), ep03_time, std::size(ep03_time)},
      {ep04, std::size(ep04), ep04_time, std::size(ep04_time)},
  };
  static std::uint32_t active{};
  static std::size_t index{};
  static std::uint64_t start_us{};

  const auto selected = ep_select;
  const auto now_us = Hardware::dwt.GetTimelineMicroseconds();
  if (selected != active) {
    active = selected;
    index = 0;
    start_us = now_us;
  }

  float rpm = 0.f;
  if (active >= 1 && active <= std::size(plans)) {
    const auto &plan = plans[active - 1];
    // 只追赶本组已过期的段，按计划边界推进，避免调度抖动累积。
    while (index < plan.count) {
      const float seconds = plan.seconds[index % plan.time_count];
      const auto duration_us =
          static_cast<std::uint64_t>(seconds * 1e6f + 0.5f);
      if (now_us - start_us < duration_us) {
        rpm = plan.rpm[index];
        break;
      }
      start_us += duration_us;
      ++index;
    }
  } else if (active == 5) {
    while (index < std::size(ep05_freq)) {
      const float hz = ep05_freq[index];
      const auto duration_us = static_cast<std::uint64_t>(5e6f / hz + 0.5f);
      const auto elapsed_us = now_us - start_us;
      if (elapsed_us < duration_us) {
        // 每个频点从零相位起算，漏拍时仍按该段实际经过时间取样。
        SineGenerator wave({ep05_amp, hz});
        if (!wave.Update(elapsed_us * 1e-6f, rpm))
          rpm = 0.f;
        break;
      }
      start_us += duration_us;
      ++index;
    }
  }
  // 组末保持零目标，直到观察到新的选择。两轮共用同一拍的命令。
  MotorApp::SetTargets(rpm, rpm);
}

volatile std::int64_t left_count{}, right_count{};
volatile std::uint64_t timestamp_us{};

void MotorApp::Control() noexcept {
  // 数据流：MG513读出原始编码器 -> MovingAverage处理数据 ->
  // WheelSpeedController计算控制器输出 -> MG513 setdrive

  auto &left = Hardware::left_motor;
  auto &right = Hardware::right_motor;
  const auto us =
      static_cast<std::uint32_t>(Hardware::dwt.GetTimelineMicroseconds());
  const float dt_s = (us - previous_sample_us) * 1e-6f;
  previous_sample_us = us;

  // 保存时间戳
  timestamp_us = us;

  const float l = target_left_rpm, r = target_right_rpm;
  if (!left_speed.AcceptsTarget(l) || !right_speed.AcceptsTarget(r))
    return StopWheels();

  // 首拍及故障恢复首拍只对齐计数与 DWT 时间，不把停机时间算进窗口。
  if (!sampled) {
    sampled = IsOk(left.RebaseSpeed()) && IsOk(right.RebaseSpeed());
    if (!sampled)
      StopWheels();
    return;
  }

  if (!IsOk(left.Update(dt_s)) || !IsOk(right.Update(dt_s)) ||
      !left_filter.Update(left.SpeedRpm(), dt_s) ||
      !right_filter.Update(right.SpeedRpm(), dt_s))
    return StopWheels();
  if (!left_filter.Ready() || !right_filter.Ready())
    return;

  left_count = Hardware::left_motor.Count();
  right_count = Hardware::right_motor.Count();

  std::int16_t left_out{}, right_out{};
  if (!left_speed.Update(l, left_filter.Value(), dt_s, left_out) ||
      !right_speed.Update(r, right_filter.Value(), dt_s, right_out) ||
      !IsOk(left.SetDrive(left_out)) || !IsOk(right.SetDrive(right_out)))
    StopWheels();
}
