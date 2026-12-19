/**
 * @file MovingAverage.hpp
 * @author Keten (2863861004@qq.com)
 * @brief 移动加权平均滤波
 * @version 0.1
 * @date 2026-12-19
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * 当等间隔采样时，weight都是相同的；非等间隔时，weight需根据实际加权配置
 * @versioninfo :
 */
#pragma once
#include <cmath>
#include <cstddef>

// 最近 N 个样本的加权移动平均。默认等权，输入单位由调用方决定。
template <std::size_t N> class MovingAverage final {
  static_assert(N > 0);

public:
  void Reset() noexcept {
    next_ = size_ = 0;
    value_ = 0;
  }

  bool Ready() const noexcept { return size_ == N; }
  float Value() const noexcept {
    return value_;
  } // 预热时按已有样本计算，空窗为零

  // 权重须为有限正值。输入或中间结果非有限时拒绝本次更新，历史不变。
  [[nodiscard]] bool Update(float value, float weight = 1.f) noexcept {
    if (!std::isfinite(value) || !std::isfinite(weight) || weight <= 0)
      return false;

    // 小窗口直接求和，避免长期滚动加减积累浮点误差。
    const Sample incoming{value * weight, weight};
    float sum = incoming.weighted_value, total = weight;
    for (std::size_t i = 0; i < size_; ++i) {
      if (i == next_)
        continue;
      sum += history_[i].weighted_value;
      total += history_[i].weight;
    }
    if (!std::isfinite(sum) || !std::isfinite(total))
      return false;
    const float mean = sum / total;
    if (!std::isfinite(mean))
      return false;

    history_[next_] = incoming;
    next_ = (next_ + 1) % N;
    if (size_ < N)
      ++size_;
    value_ = mean;
    return true;
  }

private:
  struct Sample {
    float weighted_value, weight;
  };
  Sample history_[N]{};
  std::size_t next_{}, size_{};
  float value_{};
};
