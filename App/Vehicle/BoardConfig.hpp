#pragma once

#include "GpioInterface.hpp"
#include "ImuMount.hpp"
#include "EncoderSpeed.hpp"
#include "PWMInterface.hpp"
#include "i2c.h"
#include "main.h"
#include "tim.h"
#include <cstdint>

#include "WheelSpeedController.hpp"
#include "adc.h"

namespace Board {
// SystemView 的标记编号由记录点和名称描述共用。
inline constexpr unsigned kImuAttitudeMarker = 1;
inline constexpr unsigned kMotorControlMarker = 2;

inline constexpr auto &kBatteryAdc = hadc1;
// 轮速前馈初值取自 250 rpm 时约 800‰ 的工作点。两轮可分别标定。
inline constexpr WheelSpeedController::Config kleftSpeed{
    {.kp = 12,
     .ki = 10,
     .kd = 0.1,
     .output_limit = 1000,
     .integral_limit = 200,
     .integral_separation = 0.0f},
    280,
    3.2f};
inline constexpr WheelSpeedController::Config krightSpeed{
    {.kp = 12,
     .ki = 10,
     .kd = 0.1,
     .output_limit = 1000,
     .integral_limit = 200,
     .integral_separation = 0.0f},
    280,
    3.2f};
// 本文件只把 CubeMX 已创建的外设句柄绑定到应用角色，并定义调度目标。
// 不在这里配置/启动外设；实际引脚、模式和定时器参数仍以 CubeMX 为准。

// IMU 使用 CubeMX 的 I2C1 句柄。Hardware.cpp 将此句柄交给 HardwareI2C。
inline const GpioInterface::Config kImuReady{
    MPU6050_INT_GPIO_Port, MPU6050_INT_Pin, GpioInterface::Mode::Input};
inline constexpr auto &kImuBus = hi2c1;

// MPU6050 的 7 位从机地址：AD0=低为 0x68，AD0=高为 0x69。
// 当前模块 AD0 为低。
// WHO_AM_I 两种地址都返回 0x68，不能用它判断 AD0。
inline constexpr std::uint8_t kImuAddress = 0x68;
static_assert(kImuAddress == 0x68 || kImuAddress == 0x69,
              "MPU6050 address must be the 7-bit value 0x68 or 0x69");

// 车前对应传感器 -Y，车左对应传感器 +X；车上按右手系取 +Z。
inline constexpr ImuMount kImuMount{
    {0, -1, 0}, // 车前
    {1, 0, 0},  // 车左
    {0, 0, 1}   // 车上
};
static_assert(kImuMount.IsRightHanded(),
              "IMU axes must form a right-handed basis");
// 竖直和前倾方向仍需上板实测确认。
inline constexpr bool kImuMountConfirmed = false;

// 两路电机 PWM 共用 TIM1 的计数器周期，仅占用不同通道。
// PWMInterface 根据句柄和通道枚举操作输出；CubeMX 负责 TIM1/通道底层配置。
inline constexpr auto &kMotorPwm = htim1;
inline constexpr auto kLeftPwm = PWMInterface::Channel::Ch4;
inline constexpr auto kRightPwm = PWMInterface::Channel::Ch1;
static_assert(kLeftPwm != kRightPwm,
              "Left and right motors must use different TIM1 PWM channels");

// 方向脚只配置业务归属；GPIO 模式及初始电平由 CubeMX 的 GPIO_Init 配置。
// TB6612 初始化只预置 PWM=0；SetDrive(0) 不修改方向脚。GPIO 初始输出电平由
// CubeMX 配置。 CMSIS 端口宏把寄存器基址转成指针，C++17 不允许该转换用于
// constexpr。 const 只保存地址、掩码和模式，不访问寄存器。
inline const GpioInterface::Config kLeftIn1{
    LEFT_MOTOR_IN1_GPIO_Port, LEFT_MOTOR_IN1_Pin, GpioInterface::Mode::Output};
inline const GpioInterface::Config kLeftIn2{
    LEFT_MOTOR_IN2_GPIO_Port, LEFT_MOTOR_IN2_Pin, GpioInterface::Mode::Output};
inline const GpioInterface::Config kRightIn1{RIGHT_MOTOR_IN1_GPIO_Port,
                                             RIGHT_MOTOR_IN1_Pin,
                                             GpioInterface::Mode::Output};
inline const GpioInterface::Config kRightIn2{RIGHT_MOTOR_IN2_GPIO_Port,
                                             RIGHT_MOTOR_IN2_Pin,
                                             GpioInterface::Mode::Output};

// 按车体 +X 定义左右。B570 左轮 J10 接 B 桥、TIM2，右轮 J8 接 A 桥、TIM4。
inline constexpr auto &kLeftEncoder = htim2;
inline constexpr auto &kRightEncoder = htim4;

// 按车体 +X 前进定义正方向。左轮逆时针计数增加，右轮顺时针计数减少。
// MG513P30 霍尔款按电机轴每相 13 个周期计算，输出轴一圈 1560 计数。
inline constexpr std::uint32_t kEncoderPpr = 13;
inline constexpr std::uint32_t kGearRatio = 30;
inline constexpr std::uint32_t kQuadrature = 4; // TIM_ENCODERMODE_TI12
inline constexpr auto kCountsPerTurn =
    kEncoderPpr * kGearRatio * kQuadrature; // 13*4*30 = 1560
static_assert(kCountsPerTurn > 0);
// 两轮共用 TIM1 位置锁存。仅取整块位移时可关闭过格扫描。
inline constexpr bool kUseWheelDma = true;
inline constexpr bool kScanWheelTransitions = true;
inline constexpr EncoderSpeed::Config kLeftEncoderSpeed{kCountsPerTurn, false};
inline constexpr EncoderSpeed::Config kRightEncoderSpeed{kCountsPerTurn, true};
inline constexpr bool kLeftReverseDrive = true, kRightReverseDrive = true;

// TIM3 保留前台节拍，仅直接 CNT 模式用它触发速度环。Board::kUpdateHz 会传给
// TimerInterface::ValidateUpdateRate，校验 CubeMX 生成的实际频率，不会改写 TIM3
// 配置。
inline constexpr auto &kControlTimer = htim3;

// DMA 速度环每 100 点一拍。策略定时尚未接入。
inline constexpr std::uint32_t kSampleHz = 200;
inline constexpr std::uint32_t kUpdateHz = kSampleHz;
inline constexpr std::uint32_t kPolicyHz = 50;
static_assert(kUpdateHz % kPolicyHz == 0);

// 以下只检查应用角色是否意外引用同一个 HAL 句柄对象。
// 这些编译期断言不能检查句柄内部的 Instance 是否指向同一个 TIMx，
// 也不能证明 CubeMX 通道/引脚配置正确；后两项需检查生成配置及实板映射。
static_assert(&kMotorPwm != &kLeftEncoder,
              "TIM1 motor PWM handle must differ from the left encoder handle");
static_assert(
    &kMotorPwm != &kRightEncoder,
    "TIM1 motor PWM handle must differ from the right encoder handle");
static_assert(
    &kMotorPwm != &kControlTimer,
    "TIM1 motor PWM handle must differ from the control timer handle");
static_assert(&kLeftEncoder != &kRightEncoder,
              "Left and right encoders must use different timer handles");
static_assert(&kLeftEncoder != &kControlTimer,
              "Left encoder handle must differ from the control timer handle");
static_assert(&kRightEncoder != &kControlTimer,
              "Right encoder handle must differ from the control timer handle");
} // namespace Board
