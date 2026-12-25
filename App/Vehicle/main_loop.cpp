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
#include "InterruptTiming.hpp"
#include "battery_app.hpp"
#include "imu_app.hpp"
#include "irq_timing.h"
#include "motor_app.hpp"
#include "uart_app.hpp"
#include <atomic>
#if BC_HW_SYSTEMVIEW
#include "SEGGER_SYSVIEW.h"
#endif

namespace {
// TIM3 ISR 单写，前台只取最新序号。积压时不补跑旧拍。
std::atomic<std::uint32_t> ticks{};
static_assert(std::atomic<std::uint32_t>::is_always_lock_free);
std::uint32_t consumed{};

void ControlTick(void *) noexcept {
  MotorApp::OnTimerTick();
  ticks.store(ticks.load(std::memory_order_relaxed) + 1U,
              std::memory_order_relaxed);
}

} // namespace

TimerInterface control_timer{Board::kControlTimer, ControlTick, nullptr};

// 失败时在 Error_Handler 中查看阶段和底层错误码。
volatile BspStatus app_init_status = BspStatus::NotInitialized;
const char *volatile app_init_stage = "NotStarted";
volatile BspStatus uart_service_status = BspStatus::NotInitialized;

namespace {
#if BC_HW_SYSTEMVIEW
// SystemView 使用 Cortex-M 异常号（IRQn + 16）。仅在开始记录或请求描述时发送。
void DescribeVehicle() noexcept {
  SEGGER_SYSVIEW_SendSysDesc(
      "N=bc_hw,D=STM32F103,I#14=PendSV_Motor,I#15=SysTick");
  SEGGER_SYSVIEW_SendSysDesc("I#27=DMA1_L_Wheel,I#29=DMA1_R_Wheel,"
                             "I#32=DMA1_IMU_TX,I#33=DMA1_IMU_RX");
  SEGGER_SYSVIEW_SendSysDesc("I#30=DMA1_UART_TX,I#31=DMA1_UART_RX,I#53=USART1");
  SEGGER_SYSVIEW_SendSysDesc(
      "I#44=TIM2_L_Encoder,I#45=TIM3_Tick,I#46=TIM4_R_Encoder,"
      "I#47=I2C1_Event,I#48=I2C1_Error,I#56=EXTI_IMU_DRDY");
  SEGGER_SYSVIEW_NameMarker(Board::kImuAttitudeMarker, "IMU_Attitude");
  SEGGER_SYSVIEW_NameMarker(Board::kMotorControlMarker, "Motor_Control");
}
#endif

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
#if BC_HW_SYSTEMVIEW
  if (!CheckInit("InterruptTiming",
                 InterruptTiming::Start(Hardware::dwt, DescribeVehicle)))
    return;
#elif defined(BC_HW_IRQ_TIMING)
  if (!CheckInit("InterruptTiming", InterruptTiming::Start(Hardware::dwt)))
    return;
#endif
  if (!CheckInit("Uart", Hardware::uart.Init()))
    return;
  if (!CheckInit("UartRx", Hardware::uart.StartRxDmaIdle()))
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
  // 注册 IMU 中断后开始连续采样。先让两路 DMA 就绪，再启动 5 ms 通知。
  if (!CheckInit("WheelCapture", MotorApp::StartSampling(control_timer)))
    return;
  if (!CheckInit("StartControlTimer", control_timer.Start()))
    return;

  app_init_stage = "Ready";
}

extern "C" void appLeftEncoder(void) { Hardware::left_encoder.OnInterrupt(); }
extern "C" void appRightEncoder(void) { Hardware::right_encoder.OnInterrupt(); }
extern "C" void appControlTimer(void) { control_timer.OnInterrupt(); }
extern "C" void appImuReady(void) { Hardware::imu_ready.OnInterrupt(); }

extern "C" void appWheelDma1(void) {
  Hardware::wheel_capture.OnDmaInterrupt(false);
}

extern "C" void appWheelDma3(void) {
  Hardware::wheel_capture.OnDmaInterrupt(true);
}

extern "C" void appUart(void) { Hardware::uart.OnInterrupt(); }

extern "C" void appUartTxDma(void) { Hardware::uart.OnTxDmaInterrupt(); }

extern "C" void appUartRxDma(void) { Hardware::uart.OnRxDmaInterrupt(); }

extern "C" void appI2cTxDma(void) { Hardware::bus.OnTxDmaInterrupt(); }

extern "C" void appI2cRxDma(void) { Hardware::bus.OnRxDmaInterrupt(); }

extern "C" void appI2cEvent(void) { Hardware::bus.OnEventInterrupt(); }

extern "C" void appI2cError(void) { Hardware::bus.OnErrorInterrupt(); }

extern "C" void appPendSV(void) {
  IRQ_TIMING_BEGIN();
  MotorApp::Control();
  IRQ_TIMING_END();
}

extern "C" void appLoop(void) {
  ImuApp::Service();
  UartApp::Echo();
  const auto current = ticks.load(std::memory_order_relaxed);
  if (current == consumed)
    return;
  consumed = current;
  // 每次前台节拍最多恢复一次，失败留待下一拍，不阻断其他任务。
  uart_service_status = Hardware::uart.Service();
  BatteryApp::Sample();
  ImuApp::Configure();
}
