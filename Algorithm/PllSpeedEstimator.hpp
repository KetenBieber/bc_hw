#pragma once
#include <cstdint>

// 单轴二阶锁相环。每个实例串行处理一条累计计数或位移序列。
class PllSpeedEstimator final {
public:
  enum class Status {
    Ok, NotReset, InvalidGain, InvalidInterval, UnstableStep, NumericError,
    InvalidDelta
  };

  // 连续阻尼比固定为 1。自然角频率用 rad/s，须为有限正数，
  // 且派生增益可表示为有限正 float，否则 Update 返回 InvalidGain。
  explicit constexpr PllSpeedEstimator(float omega_rad_per_s) noexcept
      : kp_(2.f * omega_rad_per_s), ki_(omega_rad_per_s * omega_rad_per_s) {}

  // 以当前计数定基，清除位置残差和速度。重复调用重新开始。
  void Reset(std::int64_t count) noexcept;

  // h = dt_s 须有限且为正，4*omega*h + (omega*h)^2 < 4。
  // 首个完整区间即可输出有符号 count/s，未限幅。失败不修改状态和输出，
  // 下次须覆盖自上次成功以来的完整区间，或由调用方重新 Reset。
  [[nodiscard]] Status Update(std::int64_t count, float dt_s,
                              float &counts_per_s) noexcept;

  // 清零残差和速度，以当前时刻为增量起点。切换输入必须先调用对应复位，
  // 否则返回 NotReset。delta_count 是完整区间内有限的有符号格数，可含小数。
  // 时间、输出与失败契约同 Update，重试时位移和时间须覆盖同一区间。
  void ResetDelta() noexcept;
  [[nodiscard]] Status UpdateDelta(float delta_count, float dt_s,
                                   float &counts_per_s) noexcept;

  // 本拍观测位置减校正后估计位置，单位为格。复位清零，更新失败保留旧值。
  // 仅在更新成功后与同拍、同基准的输入位置配对使用。
  [[nodiscard]] float PositionResidualCounts() const noexcept { return residual_; }

private:
  enum class Input : std::uint8_t { None, Count, Delta };
  [[nodiscard]] Status Correct(float delta, float dt_s, float &counts_per_s) noexcept;
  const float kp_, ki_;
  std::int64_t previous_count_{};
  float residual_{}, speed_{};
  Input input_{Input::None};
};
