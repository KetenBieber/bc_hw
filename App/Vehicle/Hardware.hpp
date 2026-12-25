/**
 * @file Hardware.hpp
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
#pragma once
#include "AdcInterface.hpp"
#include "BoardConfig.hpp"
#include "DWTInterface.hpp"
#include "EncoderDmaPair.hpp"
#include "EncoderInterface.hpp"
#include "GpioInterface.hpp"
#include "MG513Motor.hpp"
#include "MPU6050.hpp"
#include "PWMInterface.hpp"
#include "TB6612.hpp"
#include "TimerInterface.hpp"
#include "UartPort.hpp"

namespace Hardware {
extern AdcInterface battery;
extern DWTInterface dwt;
extern HardwareI2C bus;
extern UartPort uart;
extern MPU6050<HardwareI2C> imu;
extern EncoderInterface left_encoder, right_encoder;
extern PWMInterface motor_pwm;
extern GpioInterface imu_ready, left_in1, left_in2, right_in1, right_in2;
extern TB6612 left_driver, right_driver;
extern EncoderSpeed left_sensor, right_sensor;
extern MG513Motor left_motor, right_motor;
extern EncoderDmaPair wheel_capture;

// 仅供 appInit 在 CubeMX 完成 GPIO、DMA、TIM1–4、I2C1、ADC1、USART1 初始化后依次调用。
// 各阶段返回首个错误，已成功的操作不回滚。启动失败后复位，不支持在线重启。
[[nodiscard]] BspStatus InitPlatform(TimerInterface &timer) noexcept;
[[nodiscard]] BspStatus InitMotorPins() noexcept;
[[nodiscard]] BspStatus InitEncoders() noexcept;
[[nodiscard]] BspStatus PresetMotorZero() noexcept;
[[nodiscard]] BspStatus StartEncoders() noexcept;
[[nodiscard]] BspStatus StartMotors() noexcept;
[[nodiscard]] BspStatus
InitImuInterrupt(GpioInterface::Callback on_ready) noexcept;
} // namespace Hardware
