#pragma once
#include <cmath>
#include <cstdint>

// 由最近一个同向计数周期预测格内进度，对相邻两次预测位置做差分。
class InterpolatedSpeedEstimator final {
public:
  // 可选的同拍观测。Primed 和 Ok 提供沿运动方向的格内进度 [0,1]，
  // 仅 Ok 提供有符号位移（格）。错误时两项均为占位零。
  struct Observation {
    float fraction{}, delta_count{};
  };
  enum class Status {
    Ok, Primed, InvalidPeriod, InvalidInterval, DirectionMismatch, NumericError
  };

  // 采样断档、计数重置或无可信边沿时丢弃差分基准。
  void Reset() noexcept { ready_ = false; }

  // 同一时钟下的格内进度。缺少完整周期时返回 NaN，不能用零冒充边沿。
  [[nodiscard]] static float Fraction(std::uint64_t age_ticks,
                                      std::uint64_t period_ticks) noexcept {
    if (!period_ticks)
      return NAN;
    return age_ticks >= period_ticks
               ? 1.f
               : static_cast<float>(age_ticks) / period_ticks;
  }

  // count 已校正方向，reverse 表示该坐标下计数递减。
  // run_start_ticks 标识连续同向段，age_ticks 和 period_ticks 使用同一时钟。
  // dt_s 是两次采样间隔（有限正秒）。首个有效位置或新段返回 Primed。
  // 仅 Ok 写入有符号 count/s。错误清除基准，下一有效样本重新定基。
  [[nodiscard]] Status Update(std::int64_t count, bool reverse,
                              std::uint64_t run_start_ticks,
                              std::uint64_t age_ticks, std::uint64_t period_ticks,
                              float dt_s, float &counts_per_s,
                              Observation *observation = nullptr) noexcept {
    if (observation)
      *observation = {};
    if (!period_ticks) {
      Reset();
      return Status::InvalidPeriod;
    }
    if (!(dt_s > 0.f) || !std::isfinite(dt_s)) {
      Reset();
      return Status::InvalidInterval;
    }
    // 未观察到下一条边沿，最多推进至当前格的另一端。
    const float progress = Fraction(age_ticks, period_ticks);
    Status status = Status::Primed;
    if (ready_ && run_start_ticks == run_start_ && reverse == reverse_) {
      if (reverse ? count > previous_count_ : count < previous_count_) {
        Reset();
        return Status::DirectionMismatch;
      }
      // 同向段内先取整数差，避免浮点累计位置丢格和有符号减法溢出。
      const auto now = static_cast<std::uint64_t>(count);
      const auto last = static_cast<std::uint64_t>(previous_count_);
      const float steps = static_cast<float>(reverse ? last - now : now - last);
      const float delta = steps + (progress - previous_progress_);
      const float speed = delta / dt_s;
      if (!std::isfinite(speed)) {
        Reset();
        return Status::NumericError;
      }
      counts_per_s = reverse ? -speed : speed;
      if (observation)
        observation->delta_count = reverse ? -delta : delta;
      status = Status::Ok;
    }
    if (observation)
      observation->fraction = progress;
    previous_count_ = count;
    previous_progress_ = progress;
    run_start_ = run_start_ticks;
    reverse_ = reverse;
    ready_ = true;
    return status;
  }

private:
  std::int64_t previous_count_{};
  std::uint64_t run_start_{};
  float previous_progress_{};
  bool reverse_{}, ready_{};
};
