#pragma once

#include "GpioInterface.hpp"
#include "ImuMount.hpp"
#include "PWMInterface.hpp"
#include "i2c.h"
#include "main.h"
#include "WheelFeedback.hpp"
#include "tim.h"
#include <cstdint>

namespace Board {
// 本文件只把 CubeMX 已创建的外设句柄绑定到应用角色，并定义调度目标。
// 不在这里配置/启动外设；实际引脚、模式和定时器参数仍以 CubeMX 为准。

// IMU 使用 CubeMX 的 I2C1 句柄。Hardware.cpp 将此句柄交给 HardwareI2C。
inline constexpr auto &imu_bus = hi2c1;

// MPU6050 的 7 位从机地址：AD0=低为 0x68，AD0=高为 0x69。
// H5 插座未引出 AD0，当前先按模块默认低电平配置；上板确认 ACK 后再定值。
// WHO_AM_I 两种地址都返回 0x68，不能用它判断 AD0。
inline constexpr std::uint8_t imu_address = 0x68;
static_assert(imu_address == 0x68 || imu_address == 0x69,
              "MPU6050 address must be the 7-bit value 0x68 or 0x69");

// 车前对应传感器 -Y，车左对应传感器 +X；车上按右手系取 +Z。
inline constexpr ImuMount imu_mount{
    {0, -1, 0}, // 车前
    {1, 0, 0},  // 车左
    {0, 0, 1}   // 车上
};
static_assert(imu_mount.IsRightHanded(),
              "IMU axes must form a right-handed basis");
// 竖直和前倾方向仍需上板实测确认。
inline constexpr bool imu_mount_confirmed = false;

// 两路电机 PWM 共用 TIM1 的计数器周期，仅占用不同通道。
// PWMInterface 根据句柄和通道枚举操作输出；CubeMX 负责 TIM1/通道底层配置。
inline constexpr auto &motor_pwm = htim1;
inline constexpr auto left_pwm = PWMInterface::Channel::Ch4;
inline constexpr auto right_pwm = PWMInterface::Channel::Ch1;
static_assert(left_pwm != right_pwm,
              "Left and right motors must use different TIM1 PWM channels");

// 方向脚只配置业务归属；GPIO 模式及初始电平由 CubeMX 的 GPIO_Init 配置。
// 应用启动时 TB6612 将两路 IN 写低并设置 PWM=0，不自动发出运动命令。
// CMSIS 端口宏把寄存器基址转成指针，C++17 不允许该转换用于 constexpr。
// const 只保存地址、掩码和模式，不访问寄存器。
inline const GpioInterface::Config left_in1{
    LEFT_MOTOR_IN1_GPIO_Port, LEFT_MOTOR_IN1_Pin, GpioInterface::Mode::Output};
inline const GpioInterface::Config left_in2{
    LEFT_MOTOR_IN2_GPIO_Port, LEFT_MOTOR_IN2_Pin, GpioInterface::Mode::Output};
inline const GpioInterface::Config right_in1{
    RIGHT_MOTOR_IN1_GPIO_Port, RIGHT_MOTOR_IN1_Pin, GpioInterface::Mode::Output};
inline const GpioInterface::Config right_in2{
    RIGHT_MOTOR_IN2_GPIO_Port, RIGHT_MOTOR_IN2_Pin, GpioInterface::Mode::Output};

// 按车体 +X 定义左右。B570 左轮 J10 接 B 桥、TIM2，右轮 J8 接 A 桥、TIM4。
inline constexpr auto &left_encoder = htim2;
inline constexpr auto &right_encoder = htim4;

// 按车体 +X 前进定义正方向。左轮逆时针计数增加，右轮顺时针计数减少。
// MG513P30 霍尔款按电机轴每相 13 个周期计算，输出轴一圈 1560 计数。
inline constexpr std::uint32_t encoder_ppr = 13;
inline constexpr std::uint32_t gear_ratio = 30;
inline constexpr std::uint32_t quadrature = 4; // TIM_ENCODERMODE_TI12
inline constexpr auto counts_per_turn = encoder_ppr * gear_ratio * quadrature;
static_assert(counts_per_turn > 0);
inline constexpr WheelFeedback::Config left_feedback{
    false, counts_per_turn};
inline constexpr WheelFeedback::Config right_feedback{
    true, counts_per_turn};

// TIM3 产生应用采样调度中断。Board::update_hz 会传给
// TimerInterface::ValidateUpdateRate，校验 CubeMX 生成的实际频率，不会改写 TIM3
// 配置。
inline constexpr auto &control_timer = htim3;

// 名义应用采样请求频率，单位 Hz。TIM3 每两次更新中断发布一次请求，
// 因而目标为 100 次/秒。主循环延迟时会合并积压请求，实际读取率可能更低。
// 这不是 MPU6050 芯片采样率寄存器的自动配置；芯片配置在 Module 驱动中单独维护。
inline constexpr std::uint32_t sample_hz = 100;

// TIM3 更新中断目标频率，单位 Hz。设为采样请求频率的两倍，
// ControlTick 每隔一次中断才置位 sample_due。72 MHz 时对应 5 ms 一次更新。
inline constexpr std::uint32_t update_hz = 2 * sample_hz;

// 以下只检查应用角色是否意外引用同一个 HAL 句柄对象。
// 这些编译期断言不能检查句柄内部的 Instance 是否指向同一个 TIMx，
// 也不能证明 CubeMX 通道/引脚配置正确；后两项需检查生成配置及实板映射。
static_assert(&motor_pwm != &left_encoder,
              "TIM1 motor PWM handle must differ from the left encoder handle");
static_assert(
    &motor_pwm != &right_encoder,
    "TIM1 motor PWM handle must differ from the right encoder handle");
static_assert(
    &motor_pwm != &control_timer,
    "TIM1 motor PWM handle must differ from the control timer handle");
static_assert(&left_encoder != &right_encoder,
              "Left and right encoders must use different timer handles");
static_assert(&left_encoder != &control_timer,
              "Left encoder handle must differ from the control timer handle");
static_assert(&right_encoder != &control_timer,
              "Right encoder handle must differ from the control timer handle");
} // namespace Board
