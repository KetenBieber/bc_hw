#pragma once
#include "WheelFeedback.hpp"
#include "tim.h"
#include <cstdint>

namespace Board {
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
inline constexpr std::uint32_t period_ms = 10;
} // namespace Board
