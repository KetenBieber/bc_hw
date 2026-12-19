#pragma once

#include <cstddef>
#include <cstdint>

namespace MotorId {

// PA6 的 12 位码，按 3.3 V 参考、1/11 分压直接换算为 VM。
constexpr float SupplyVolts(std::uint16_t adc) noexcept {
  return adc * (3.3f * 11.f / 4095.f);
}

// 一个恒压段只填 ticks、bias_v。扫频段的频率在段内线性变化。
struct Segment {
  std::uint32_t ticks;
  float bias_v;
  float amplitude_v{}, start_hz{}, end_hz{};
};

// 所有限值由实验者按台架条件给出。单位分别为微秒、伏和千分比。
struct Settings {
  std::uint32_t period_us, tolerance_us;
  float min_vm_v, max_vm_v;
  std::uint16_t max_permille;
};

enum class State { Idle, Running, Done, Fault };
enum class Error { None, Plan, Timing, Adc, Supply, Moving, Range, Drive, Stop, Aborted };

class Trial final {
public:
  // 借用计划直到结束。首尾必须为零电压，额外保留一行终点反馈。
  [[nodiscard]] bool Begin(Settings settings, const Segment *plan, std::size_t length) noexcept;
  [[nodiscard]] bool Step(std::uint32_t us, std::int64_t count, std::uint16_t adc,
                          std::int16_t &duty_permille) noexcept;
  void Abort(Error reason = Error::Aborted) noexcept;
  State Status() const noexcept { return state_; }
  Error Failure() const noexcept { return error_; }
  std::uint32_t ElapsedUs() const noexcept { return last_us_ - start_us_; }
  std::int32_t Count() const noexcept { return relative_; }

private:
  bool ValidPlan() const noexcept;
  bool CheckTime(std::uint32_t us) noexcept;
  bool CheckCount(std::int64_t count, std::int32_t &relative) noexcept;
  float RequestedVoltage() const noexcept;
  bool ComputeDuty(float request, std::uint16_t adc, std::int16_t &duty) noexcept;
  void Advance() noexcept;
  bool Fail(Error reason) noexcept;
  Settings settings_{};
  const Segment *plan_{};
  std::size_t length_{}, index_{};
  std::int32_t relative_{};
  std::uint32_t tick_{}, start_us_{}, last_us_{};
  std::int64_t origin_{};
  State state_{State::Idle};
  Error error_{Error::None};
};

} // namespace MotorId
