#pragma once
#include "EncoderSpeed.hpp"

class EncoderDmaPair;
class TimerInterface;

// 只在新块 Ok 后读取。未选用的算法字段为 0，边沿读数还要求 Fresh。
struct WheelSpeed {
  float m_rpm{}, t_rpm{}, mt_rpm{}, feedback_rpm{};
  EncoderSpeed::EdgeState state{EncoderSpeed::EdgeState::Disabled};
  float pll_rpm{}; // 仅正式应用更新，独立于边沿状态和反馈选择
  bool pll_valid{};
};
extern volatile WheelSpeed left_speed_sample, right_speed_sample;
extern volatile BspStatus wheel_status;
extern volatile std::uint32_t wheel_blocks, wheel_sample_version;

// DWT 初始化后在前台按需调用，首次调用开始计时。
void ep_set_target() noexcept;

namespace MotorApp {
// 正式任务已消费双轮数据。独立使用时由同一个前台先读块，再选择反馈。
[[nodiscard]] BspStatus ReadWheelDma(EncoderDmaPair &source, EncoderSpeed &left,
                                     EncoderSpeed &right, bool scan,
                                     std::uint32_t sequence = 0) noexcept;
[[nodiscard]] float WithHold(const EncoderSpeed &sensor, float fresh,
                             float fallback) noexcept;
[[nodiscard]] WheelSpeed SelectFeedback(const EncoderSpeed &sensor) noexcept;

// PWM、编码器和电机初始化后，TIM3 开始调度前调用一次。
[[nodiscard]] BspStatus StartSampling(const TimerInterface &clock) noexcept;
// 仅前台调用。两轮目标为输出轴 rpm，前进为正，下次 Control 生效。
void SetTargets(float left_rpm, float right_rpm) noexcept;
// TIM3 向直接 CNT 模式发布控制请求，DMA 模式只检查采集是否失联。
void OnTimerTick() noexcept;
// 仅 PendSV 调用。每次最多处理最新一拍，禁止前台并发调用。
void Control() noexcept;
} // namespace MotorApp
