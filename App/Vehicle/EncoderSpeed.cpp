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
#include "EncoderSpeed.hpp"
#include <cmath>

BspStatus EncoderSpeed::Init() noexcept {
  if (!std::isfinite(config_.counts_per_turn) || config_.counts_per_turn < 1)
    return BspStatus::InvalidConfiguration;
  if (!encoder_.IsRunning())
    return BspStatus::NotInitialized;
  if (!state_.source) {
    // 首次采样前，位置零点和测速起点相同。之后只有测速起点随采样推进。
    previous_ = origin_ = encoder_.GetAbsoluteCount();
    state_.source = &encoder_;
  }
  return BspStatus::Ok;
}

BspStatus EncoderSpeed::RebaseSpeed() noexcept {
  if (!state_.source || !encoder_.IsRunning())
    return BspStatus::NotInitialized;
  if (encoder_.ChannelsBusy())
    return BspStatus::ResourceConflict;
  RebaseSpeed(EncoderSample{encoder_.GetAbsoluteCount()});
  return BspStatus::Ok;
}

void EncoderSpeed::RebaseSpeed(const EncoderSample &sample) noexcept {
  SetPosition(sample.count);
  last_run_ = {};
  TrackEdges(sample);
  delta_ = 0;
  elapsed_s_ = state_.rpm = 0;
}

BspStatus EncoderSpeed::Update(float dt_s) noexcept {
  if (!state_.source || !encoder_.IsRunning())
    return BspStatus::NotInitialized;
  if (encoder_.ChannelsBusy())
    return BspStatus::ResourceConflict;
  if (!std::isfinite(dt_s) || dt_s <= 0)
    return BspStatus::InvalidArgument;
  const auto count = encoder_.GetAbsoluteCount();
  const auto delta = ForwardDelta(count, previous_);
  const float rpm =
      static_cast<float>(delta) / config_.counts_per_turn * 60.f / dt_s;
  if (!std::isfinite(rpm))
    return BspStatus::InvalidArgument;
  SetPosition(count);
  edges_ = {};
  last_run_ = {};
  delta_ = delta;
  elapsed_s_ = dt_s;
  state_.rpm = rpm;
  return BspStatus::Ok;
}

BspStatus EncoderSpeed::Observe(const EncoderSample &sample,
                                float dt_s) noexcept {
  if (!state_.Ready())
    return BspStatus::NotInitialized;
  if (!std::isfinite(dt_s) || dt_s <= 0)
    return BspStatus::InvalidArgument;
  delta_ = ForwardDelta(sample.count, previous_);
  elapsed_s_ = dt_s;
  SetPosition(sample.count);
  TrackEdges(sample);
  return BspStatus::Ok;
}

void EncoderSpeed::TrackEdges(const EncoderSample &sample) noexcept {
  edges_ = {};
  if (!sample.clock_hz) {
    last_run_ = {};
    return;
  }
  const auto &run = sample.edges;
  const bool lost = run.faults != last_run_.faults;
  if (lost || !run.has_edge || run.first_ticks == run.last_ticks) {
    edges_.state = lost ? EdgeState::Lost : EdgeState::Waiting;
  } else {
    // 换向或首拍从本段第一格开始。空拍不会移动窗口起点。
    const bool restart =
        !last_run_.has_edge || run.first_ticks > last_run_.last_ticks;
    const auto start = restart ? run.first_ticks : last_run_.last_ticks;
    edges_.clock_hz = sample.clock_hz;
    edges_.last_ticks = run.last_ticks - run.previous_ticks;
    edges_.age_ticks = sample.now_ticks - run.last_ticks;
    edges_.span_ticks = run.last_ticks - start;
    edges_.periods = restart ? run.periods : run.periods - last_run_.periods;
    edges_.state = edges_.span_ticks ? EdgeState::Fresh : EdgeState::NoNewEdge;
    const float sign = run.down != config_.reverse_encoder ? -1.f : 1.f;
    edges_.signed_scale =
        sign * 60.f * sample.clock_hz / config_.counts_per_turn;
  }
  last_run_ = run;
}

void EncoderSpeed::SetPosition(std::int64_t count) noexcept {
  previous_ = count;
  state_.count = ForwardDelta(count, origin_);
  state_.turns = static_cast<float>(state_.count) / config_.counts_per_turn;
}

float EncoderSpeed::MRpm() const noexcept {
  return elapsed_s_ > 0 ? static_cast<float>(delta_) / config_.counts_per_turn *
                              60.f / elapsed_s_
                        : 0.f;
}

void EncoderSpeed::Observe(const EncoderSample &end, std::int32_t delta,
                           float elapsed_s, bool first) noexcept {
  if (first) {
    last_run_ = {};
    state_.rpm = 0;
  }
  SetPosition(end.count);
  delta_ = ForwardDelta(delta, 0);
  elapsed_s_ = elapsed_s;
  TrackEdges(end);
}
