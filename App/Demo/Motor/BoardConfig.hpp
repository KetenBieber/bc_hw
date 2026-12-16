#pragma once
#include "GpioInterface.hpp"
#include "PWMInterface.hpp"
#include "main.h"
#include "tim.h"
#include "WheelFeedback.hpp"

namespace Board {
// B570 右轮 J8，TB6612 A 桥与 TIM4 编码器。
inline constexpr auto &right_encoder = htim4;
inline constexpr bool reverse_right_encoder = true;
inline constexpr auto &motor_pwm = htim1;
inline constexpr auto right_pwm = PWMInterface::Channel::Ch1;
inline const GpioInterface::Config right_in1{
    RIGHT_MOTOR_IN1_GPIO_Port, RIGHT_MOTOR_IN1_Pin, GpioInterface::Mode::Output};
inline const GpioInterface::Config right_in2{
    RIGHT_MOTOR_IN2_GPIO_Port, RIGHT_MOTOR_IN2_Pin, GpioInterface::Mode::Output};
inline constexpr std::uint32_t period_ms = 10;
} // namespace Board
