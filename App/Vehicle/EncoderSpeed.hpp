/**
 * @file EncoderSpeed.hpp
 * @author Keten (2863861004@qq.com)
 * @brief 编码器m/t法测速
 * @version 0.1
 * @date 2026-12-23
 *
 * @copyright Copyright (c) 2026
 *
 */
#pragma once
#include "MotorState.hpp"
#include <cstdint>

// 同向连续的正交计数事件，时间单位为参考时钟 tick。
// has_edge 时首末时刻有效，首末不同时 previous_ticks 有效。
struct EncoderEdgeRun {
  std::uint64_t first_ticks{}, previous_ticks{}, last_ticks{};
  std::uint32_t periods{}, faults{};
  bool has_edge{}, down{};
};
struct EncoderSample {
  std::int64_t count{}; // 与 GetAbsoluteCount 同一基准
  EncoderEdgeRun edges{};
  std::uint64_t now_ticks{};
  std::uint32_t clock_hz{}; // 未选择计时时为 0
};

// 每轮一个测速器。直接计数与 DMA 共用位置基准和符号约定。
class EncoderSpeed final {
public:
  struct Config {
    float counts_per_turn;
    bool reverse_encoder;
  };
  // 仅 Fresh 时启用的方法有新结果。一个周期为相邻两次同向正交计数之间的间隔。
  enum class EdgeState : std::uint8_t {
    Disabled,  // 未启用逐格计时
    Waiting,   // 尚无完整周期，包括重新定基和换向
    Fresh,     // 本拍取得一个或多个新周期
    NoNewEdge, // 已有过完整周期，本拍无新周期
    Lost       // 计数或时间不连续
  };
  // 已按同一时间轴整理好的区间。查询只读，不推进任何历史。
  struct EdgeWindow {
    EdgeState state{EdgeState::Disabled};
    std::uint32_t periods{};
    std::uint64_t last_ticks{}, span_ticks{}, age_ticks{};
    float signed_scale{}; // 60 × 时钟频率 / 每圈格数，含方向
    std::uint32_t clock_hz{};

    [[nodiscard]] float TRpm() const noexcept {
      return state == EdgeState::Fresh ? signed_scale / last_ticks : 0.f;
    }
    [[nodiscard]] float MtRpm() const noexcept {
      return state == EdgeState::Fresh ? signed_scale * periods / span_ticks
                                       : 0.f;
    }
  };

  EncoderSpeed(Config config, EncoderInterface &encoder) noexcept
      : config_(config), encoder_(encoder) {}
  EncoderSpeed(const EncoderSpeed &) = delete;
  EncoderSpeed &operator=(const EncoderSpeed &) = delete;
  [[nodiscard]] BspStatus Init() noexcept;
  [[nodiscard]] BspStatus RebaseSpeed() noexcept;
  // 单轮普通计数的便捷入口。外部采集用 Observe，不再二次读 CNT。
  [[nodiscard]] BspStatus Update(float dt_s) noexcept;
  [[nodiscard]] const EncoderEdgeRun &LastRun() const noexcept {
    return last_run_;
  }

  // DMA 路径只提交已完成的采样，不选算法。调用方独立读取任意组合。
  void Observe(const EncoderSample &end, std::int32_t delta, float elapsed_s,
               bool first) noexcept;
  [[nodiscard]] const MotorState &State() const noexcept { return state_; }
  [[nodiscard]] const EdgeWindow &Edges() const noexcept { return edges_; }
  [[nodiscard]] float MRpm() const noexcept;
  void Publish(float rpm) noexcept { state_.rpm = rpm; }
  [[nodiscard]] std::int64_t Count() const noexcept { return state_.count; }
  [[nodiscard]] float SpeedRpm() const noexcept { return state_.rpm; }

private:
  void TrackEdges(const EncoderSample &sample) noexcept;
  void SetPosition(std::int64_t count) noexcept;
  std::int64_t ForwardDelta(std::int64_t count,
                            std::int64_t base) const noexcept {
    return config_.reverse_encoder ? base - count : count - base;
  }

  const Config config_;
  EncoderInterface &encoder_;
  MotorState state_{};
  std::int64_t origin_{0}, previous_{0};
  std::int64_t delta_{};
  float elapsed_s_{};
  EdgeWindow edges_{};
  EncoderEdgeRun last_run_{};
};
