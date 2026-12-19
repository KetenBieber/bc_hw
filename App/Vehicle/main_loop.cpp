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
#include "Hardware.hpp"
#include "battery_app.hpp"
#include "imu_app.hpp"
#include "motor_app.hpp"
#include <atomic>

namespace {
std::atomic<bool> sample_due{false};
static_assert(std::atomic<bool>::is_always_lock_free);

void ControlTick(void *) noexcept {
  sample_due.store(true, std::memory_order_relaxed);
#if !defined(DEBUG)
  __SEV();
#endif
}

} // namespace

TimerInterface control_timer{&Board::kControlTimer, ControlTick, nullptr};

// 失败时在 Error_Handler 中查看阶段和底层错误码。
volatile BspStatus app_init_status = BspStatus::NotInitialized;
const char *volatile app_init_stage = "NotStarted";

namespace {
bool CheckInit(const char *stage, BspStatus status) noexcept {
  app_init_stage = stage;
  app_init_status = status;
  if (IsOk(status))
    return true;
  Error_Handler();
  return false;
}

} // namespace

extern "C" void appInit(void) {
  // 先检查控制频率，再初始化硬件和定时器路由。
  if (!CheckInit("Platform", Hardware::InitPlatform(control_timer)))
    return;
  if (!CheckInit("MotorPins", Hardware::InitMotorPins()))
    return;
  if (!CheckInit("Encoders", Hardware::InitEncoders()))
    return;
  if (!CheckInit("ControlTimer", control_timer.Init()))
    return;

  // 确认两路输出均为零，先启动反馈，再启动驱动。
  if (!CheckInit("MotorZero", Hardware::PresetMotorZero()))
    return;
  if (!CheckInit("StartEncoders", Hardware::StartEncoders()))
    return;
  if (!CheckInit("StartMotors", Hardware::StartMotors()))
    return;

  // 最后接入数据就绪中断并开启控制节拍。
  if (!CheckInit("ImuInterrupt", ImuApp::Init()))
    return;
  if (!CheckInit("StartControlTimer", control_timer.Start()))
    return;

  app_init_stage = "Ready";
}

extern "C" void appLoop(void) {
  const bool completed = ImuApp::Service();

  // ep_set_target();
  // TIM3 每 5 ms 通知一次，积压节拍合并，禁止补跑旧控制量。
  if (sample_due.exchange(false, std::memory_order_relaxed)) {
    MotorApp::Control();
    BatteryApp::Sample();
    ImuApp::Configure();
  } else if (!completed) {
#if !defined(DEBUG)
    __WFE();
#endif
  }
}
