#pragma once
#include "EncoderSpeed.hpp"
#include "EncoderDmaPair.hpp"

class TimerInterface;

// 只在新块 Ok 后读取，前进为正。SWD 读前后核对 wheel_sample_version 为同一偶数。
struct WheelSpeed {
  float m_rpm{}, mt_rpm{}, feedback_rpm{};
  EncoderSpeed::EdgeState state{EncoderSpeed::EdgeState::Disabled};
  float pll_rpm{}; // 仅正式应用更新，独立于边沿状态和反馈选择
  bool pll_valid{};
  float interp_rpm{}; // 同向段内相邻两拍插值位置差分
  bool interp_valid{};
  // SWD 同拍绘图。位置以整圈为基准，跨圈和换向时断开曲线。
  bool interp_position_valid{};
  float raw_turn_count{}, interp_turn_count{};
  // 与各自输入使用同一圈的有符号格数。分别检查 pll_valid、interp_pll_valid。
  float pll_turn_count{}, interp_pll_turn_count{};
  float interp_fraction{}, interp_delta_count{};
  std::uint64_t interp_period_ticks{}, interp_age_ticks{}; // 50 us/tick
  float interp_pll_rpm{}; // 插值位移驱动的独立 PLL，仅供观测
  bool interp_pll_valid{};
};
extern volatile WheelSpeed left_speed_sample, right_speed_sample;
extern volatile BspStatus wheel_status;
extern volatile std::uint32_t wheel_blocks, wheel_sample_version;

namespace MotorApp {
// 成功时 interval_s 返回块末间隔秒数，首块为零。正式任务已消费双轮数据。独立使用时由同一个前台先读块，再选择反馈。
[[nodiscard]] BspStatus ReadWheelDma(EncoderDmaPair &source, EncoderSpeed &left,
                                     EncoderSpeed &right, bool scan,
                                     float &interval_s, std::uint32_t sequence = 0) noexcept;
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
