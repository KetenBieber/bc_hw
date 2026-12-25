#pragma once
#include <cmath>

// 一阶低通，每条信号独立持有一个对象。时间常数越大，平滑越强，响应越慢。
class LowPassFilter final {
public:
  enum class Status {
    Ok, InvalidTimeConstant, InvalidInterval, InvalidInput, NumericError
  };

  // 时间常数为有限正秒，非法配置由 Update 报告。
  explicit constexpr LowPassFilter(float time_constant_s) noexcept
      : time_constant_s_(time_constant_s) {}

  // 丢弃历史，下一次成功更新直接输出输入值。
  void Reset() noexcept { ready_ = false; }

  // input 为有限标量，dt_s 为相邻有效样本间隔（有限正秒，首样本也检查）。
  // 输出沿用输入的单位和方向，不限幅。失败时不改写输出或历史。
  [[nodiscard]] Status Update(float input, float dt_s, float &output) noexcept {
    if (!std::isfinite(time_constant_s_) || time_constant_s_ <= 0.f)
      return Status::InvalidTimeConstant;
    if (!std::isfinite(dt_s) || dt_s <= 0.f)
      return Status::InvalidInterval;
    if (!std::isfinite(input))
      return Status::InvalidInput;

    float next = input;
    if (ready_) {
      // 后向欧拉离散化，按本次间隔计算权重。
      const float alpha = dt_s / (time_constant_s_ + dt_s);
      next = value_ + alpha * (input - value_);
      if (!(alpha > 0.f) || !std::isfinite(next))
        return Status::NumericError;
    }
    ready_ = true;
    value_ = next;
    output = next;
    return Status::Ok;
  }

private:
  const float time_constant_s_;
  float value_{};
  bool ready_{};
};
