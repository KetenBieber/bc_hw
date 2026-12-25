/**
 * @file Hardware.cpp
 * @author Keten (2863861004@qq.com)
 * @brief 硬件资源声明和初始化
 * @version 0.1
 * @date 2026-12-19
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#include "Hardware.hpp"

namespace Hardware {
AdcInterface battery{Board::kBatteryAdc};
static UartPort::Packet uart_packets[Board::kUartRxDepth]{};
static UartPort::RxBuffer uart_rx{uart_packets};
static std::uint8_t uart_tx[2][Board::kUartTxBytes]{};
UartPort uart{Board::kUart, &uart_rx, uart_tx};
DWTInterface dwt{};
HardwareI2C bus{Board::kImuBus,
                [](std::uint32_t us) noexcept { dwt.DelayMicroseconds(us); },
                []() noexcept { return dwt.GetTimelineMicroseconds(); }};
MPU6050<HardwareI2C> imu{bus, Board::kImuAddress};
GpioInterface imu_ready{Board::kImuReady};

EncoderInterface left_encoder{Board::kLeftEncoder};
EncoderInterface right_encoder{Board::kRightEncoder};
PWMInterface motor_pwm{Board::kMotorPwm};
GpioInterface left_in1{Board::kLeftIn1};
GpioInterface left_in2{Board::kLeftIn2};
GpioInterface right_in1{Board::kRightIn1};
GpioInterface right_in2{Board::kRightIn2};
TB6612 left_driver{motor_pwm, Board::kLeftPwm, left_in1, left_in2};
TB6612 right_driver{motor_pwm, Board::kRightPwm, right_in1, right_in2};

// 电机只借用最终状态。切换测速来源不改变电机接口。
EncoderSpeed left_sensor{Board::kLeftEncoderSpeed, left_encoder};
EncoderSpeed right_sensor{Board::kRightEncoderSpeed, right_encoder};
MG513Motor left_motor{left_sensor.State(), left_driver,
                      Board::kLeftReverseDrive};
MG513Motor right_motor{right_sensor.State(), right_driver,
                       Board::kRightReverseDrive};

// 两个环形缓冲区共用 TIM1 的更新触发。放在被借用对象之后，析构时先撤销 DMA。
static volatile std::uint16_t capture_rings[2][2 * Board::kCaptureBlockSize]{};
EncoderDmaPair wheel_capture{Board::kWheelCapture, left_encoder, right_encoder,
                              capture_rings};

BspStatus InitPlatform(TimerInterface &timer) noexcept {
  // platform级别初始化
  if (auto status = battery.Init(); !IsOk(status))
    return status;
  if (auto status = timer.ValidateUpdateRate(Board::kUpdateHz); !IsOk(status))
    return status;
  if (auto status = dwt.Init(); !IsOk(status))
    return status;
  return bus.Init();
}

BspStatus InitMotorPins() noexcept {
  // 电机初始化
  if (auto status = motor_pwm.Init(); !IsOk(status))
    return status;
  if (auto status = left_in1.Init(); !IsOk(status))
    return status;
  if (auto status = left_in2.Init(); !IsOk(status))
    return status;
  if (auto status = right_in1.Init(); !IsOk(status))
    return status;
  return right_in2.Init();
}

BspStatus InitEncoders() noexcept {
  // 编码器初始化
  if (auto status = left_encoder.Init(); !IsOk(status))
    return status;
  return right_encoder.Init();
}

BspStatus PresetMotorZero() noexcept {
  // 两个通道共用 TIM1。在启动任何一路之前先清零两路比较值。
  if (auto status = motor_pwm.SetDutyPermille(Board::kLeftPwm, 0);
      !IsOk(status))
    return status;
  return motor_pwm.SetDutyPermille(Board::kRightPwm, 0);
}

BspStatus StartEncoders() noexcept {
  if (auto status = left_encoder.Start(); !IsOk(status))
    return status;
  return right_encoder.Start();
}

BspStatus StartMotors() noexcept {
  // TB6612 绑定通道时要求 PWM 已运行，方向引脚已配置为输出。
  if (auto status = motor_pwm.Start(Board::kLeftPwm); !IsOk(status))
    return status;
  if (auto status = motor_pwm.Start(Board::kRightPwm); !IsOk(status))
    return status;
  if (auto status = left_driver.Init(); !IsOk(status))
    return status;
  if (auto status = right_driver.Init(); !IsOk(status))
    return status;
  if (auto status = left_sensor.Init(); !IsOk(status))
    return status;
  if (auto status = right_sensor.Init(); !IsOk(status))
    return status;
  if (auto status = left_motor.Init(); !IsOk(status))
    return status;
  return right_motor.Init();
}

BspStatus InitImuInterrupt(GpioInterface::Callback on_ready) noexcept {
  if (auto status = imu_ready.Init(); !IsOk(status))
    return status;
  return imu_ready.RegisterExti(on_ready);
}
} // namespace Hardware
