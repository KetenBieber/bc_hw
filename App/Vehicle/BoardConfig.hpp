#pragma once

#include "EncoderSpeed.hpp"
#include "EncoderDmaPair.hpp"
#include "GpioInterface.hpp"
#include "PWMInterface.hpp"
#include "HardwareI2C.hpp"
#include "main.h"
#include "tim.h"
#include "UartPort.hpp"
#include "WheelSpeedController.hpp"
#include "adc.h"
#include <cstdint>

// 每一行指定车体某个正轴在传感器坐标系中的方向。只适用于正交安装。
struct ImuMount {
  struct Axis {
    int x, y, z;
    constexpr int Dot(Axis b) const noexcept {
      return x * b.x + y * b.y + z * b.z;
    }
    template <class Vector> constexpr float Project(Vector v) const noexcept {
      return x * v.x + y * v.y + z * v.z;
    }
  };
  Axis forward, left, up;

  constexpr bool IsRightHanded() const noexcept {
    const auto a = forward, b = left;
    const Axis cross{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z,
                     a.x * b.y - a.y * b.x};
    return a.Dot(a) == 1 && b.Dot(b) == 1 && up.Dot(up) == 1 &&
           cross.Dot(up) == 1;
  }

  template <class Vector> constexpr Vector ToBody(Vector v) const noexcept {
    return {forward.Project(v), left.Project(v), up.Project(v)};
  }
};

namespace Board {
// F1 LL 的 Pin 同时编码了 CRL/CRH 选择，GPIO 接口只接收位掩码。
constexpr std::uint16_t PinMask(std::uint32_t pin) noexcept {
  return static_cast<std::uint16_t>(pin >> GPIO_PIN_MASK_POS);
}
// SystemView 的标记编号由记录点和名称描述共用。
inline constexpr unsigned kImuAttitudeMarker = 1;
inline constexpr unsigned kMotorControlMarker = 2;

inline auto *const kBatteryAdc = ADC1;
// 按 RX、TX 顺序指定 MX 已配置的通道。TIM1 CH2 仅内部比较，TIM4 CH3 仅锁存。
inline constexpr unsigned kUartRxDepth = 4, kUartTxBytes = 64;
inline const UartPort::Config kUart{
    USART1, {DMA1, LL_DMA_CHANNEL_5}, {DMA1, LL_DMA_CHANNEL_4}};

// 轮速前馈初值取自 250 rpm 时约 800‰ 的工作点。两轮可分别标定。
inline constexpr WheelSpeedController::Config kLeftSpeed{
    {.kp = 12,
     .ki = 10,
     .kd = 0.1,
     .output_limit = 1000,
     .integral_limit = 200,
     .integral_separation = 0.0f},
    280,
    3.2f};
inline constexpr WheelSpeedController::Config kRightSpeed{
    {.kp = 12,
     .ki = 10,
     .kd = 0.1,
     .output_limit = 1000,
     .integral_limit = 200,
     .integral_separation = 0.0f},
    280,
    3.2f};

// IMU 总线由 App 独占。清线引脚按 SCL、SDA 排列，使用单个 GPIO 位掩码。
inline const GpioInterface::Config kImuReady{
    MPU6050_INT_GPIO_Port, PinMask(MPU6050_INT_Pin), GpioInterface::Mode::Input};
inline const HardwareI2C::Config kImuBus{
    I2C1, {DMA1, LL_DMA_CHANNEL_7}, {DMA1, LL_DMA_CHANNEL_6},
    {GPIOB, PinMask(LL_GPIO_PIN_8)}, {GPIOB, PinMask(LL_GPIO_PIN_9)}};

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
// PWMInterface 根据外设地址和通道枚举操作输出；CubeMX 负责 TIM1/通道底层配置。
inline auto *const kMotorPwm = TIM1;
inline constexpr auto kLeftPwm = PWMInterface::Channel::Ch4;
inline constexpr auto kRightPwm = PWMInterface::Channel::Ch1;
// 方向脚只配置业务归属；GPIO 模式及初始电平由 CubeMX 的 GPIO_Init 配置。
// TB6612 初始化只预置 PWM=0；SetDrive(0) 不修改方向脚。GPIO 初始输出电平由
// CubeMX 配置。 CMSIS 端口宏把寄存器基址转成指针，C++17 不允许该转换用于
// constexpr。 const 只保存地址、掩码和模式，不访问寄存器。
inline const GpioInterface::Config kLeftIn1{
    LEFT_MOTOR_IN1_GPIO_Port, PinMask(LEFT_MOTOR_IN1_Pin), GpioInterface::Mode::Output};
inline const GpioInterface::Config kLeftIn2{
    LEFT_MOTOR_IN2_GPIO_Port, PinMask(LEFT_MOTOR_IN2_Pin), GpioInterface::Mode::Output};
inline const GpioInterface::Config kRightIn1{RIGHT_MOTOR_IN1_GPIO_Port,
                                             PinMask(RIGHT_MOTOR_IN1_Pin),
                                             GpioInterface::Mode::Output};
inline const GpioInterface::Config kRightIn2{RIGHT_MOTOR_IN2_GPIO_Port,
                                             PinMask(RIGHT_MOTOR_IN2_Pin),
                                             GpioInterface::Mode::Output};

// 按车体 +X 定义左右。B570 左轮 J10 接 B 桥、TIM2，右轮 J8 接 A 桥、TIM4。
inline auto *const kLeftEncoder = TIM2;
inline auto *const kRightEncoder = TIM4;

// 按车体 +X 前进定义正方向。左轮逆时针计数增加，右轮顺时针计数减少。
// MG513P30 霍尔款按电机轴每相 13 个周期计算，输出轴一圈 1560 计数。
inline constexpr std::uint32_t kEncoderPpr = 13;
inline constexpr std::uint32_t kGearRatio = 30;
inline constexpr std::uint32_t kQuadrature = 4; // LL_TIM_ENCODERMODE_X4_TI12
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
inline auto *const kControlTimer = TIM3;

// DMA 速度环每 100 点一拍，与 TIM3 更新频率一致。
inline constexpr std::uint32_t kUpdateHz = 200;
// F103 ITR0 由 TIM1 更新触发。TIM2_CC3 请求 CH1，TIM1_CC2 请求 CH3。
// TIM4_CC3 只锁存，关闭其 DMA 请求，CH5 留给 USART1_RX。
inline constexpr unsigned kCaptureHz = 20000;
static_assert(kCaptureHz % kUpdateHz == 0);
inline constexpr unsigned kCaptureBlockSize = kCaptureHz / kUpdateHz;
inline const EncoderDmaPair::Config kWheelCapture{
    kMotorPwm, {DMA1, LL_DMA_CHANNEL_1}, {DMA1, LL_DMA_CHANNEL_3}, kCaptureHz};
// 双轮 PLL 自然角频率 (rad/s)。调低可减小量化波动，跟踪也会变慢。
inline constexpr float kPllNaturalFrequencyRadPerS = 80.f;
// 默认等带宽对照。单独扫插值 PLL 时只改这一项，单位 rad/s。
inline constexpr float kInterpPllNaturalFrequencyRadPerS =
    kPllNaturalFrequencyRadPerS;

} // namespace Board
