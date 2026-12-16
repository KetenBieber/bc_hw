#pragma once

#include <cstdint>

// 反馈符号只在这里转换。输入是 BSP 扩展计数，绝不能直接对 16 位 CNT 取反。
struct WheelFeedback {
  struct Config {
    bool reverse_encoder;
    std::uint32_t counts_per_turn; // 输出轴计数，已含正交倍频和减速比
  };

  static constexpr std::int64_t ForwardCount(std::int64_t count,
                                             bool reverse) noexcept {
    return reverse ? -count : count;
  }

  // 一个采样周期读一次。首次或同毫秒采样只更新位置，速度无效。
  // 相邻采样间隔须小于 HAL 32 位毫秒计数器一次回绕。
  void Update(std::int64_t count, std::uint32_t now_ms,
              Config config) noexcept {
    const auto previous = forward_count;
    encoder_count = count;
    forward_count = ForwardCount(count, config.reverse_encoder);
    dt_ms = sampled_ ? now_ms - previous_ms_ : 0;
    previous_ms_ = now_ms;
    sampled_ = true;
    speed_valid = dt_ms != 0;
    speed_counts_per_s =
        speed_valid
            ? static_cast<float>(forward_count - previous) * 1000.f / dt_ms
            : 0.f;
    const float turns_per_count =
        config.counts_per_turn ? 1.f / config.counts_per_turn : 0.f;
    position_turns = static_cast<float>(forward_count) * turns_per_count;
    speed_rpm = speed_counts_per_s * 60.f * turns_per_count;
  }

  void Reset() noexcept { *this = {}; }

  std::int64_t encoder_count{}, forward_count{};
  std::uint32_t dt_ms{};
  float speed_counts_per_s{}, position_turns{}, speed_rpm{};
  bool speed_valid{};

private:
  std::uint32_t previous_ms_{};
  bool sampled_{};
};
