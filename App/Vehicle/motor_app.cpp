/**
 * @file motor_app.cpp
 * @author Keten (2863861004@qq.com)
 * @brief 双轮采样、测速与速度闭环
 * @version 0.1
 * @date 2026-12-19
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */

#include "motor_app.hpp"
#include "Hardware.hpp"
#include "InterruptTiming.hpp"
#include "InterpolatedSpeedEstimator.hpp"
#include "PendSV.hpp"
#include "PllSpeedEstimator.hpp"
#include "WheelPerformance.hpp"
#include "WheelSpeedController.hpp"
#include <atomic>
#include <cstdint>

// 保留 SWD 观测名。前台代码通过 SetTargets 一次提交两轮目标。
volatile float target_left_rpm{};
volatile float target_right_rpm{};

namespace {
WheelSpeedController left_speed{Board::kLeftSpeed}, right_speed{Board::kRightSpeed};
bool sampled{};

void StopWheels() noexcept {
  sampled = false;
  left_speed.Reset();
  right_speed.Reset();
  const auto left = Hardware::left_motor.SetDrive(0);
  const auto right = Hardware::right_motor.SetDrive(0);
  if (!IsOk(left) || !IsOk(right)) {
    (void)Hardware::motor_pwm.Stop(Board::kLeftPwm);
    (void)Hardware::motor_pwm.Stop(Board::kRightPwm);
  }
}
} // namespace

void MotorApp::SetTargets(float left_rpm, float right_rpm) noexcept {
  // 前台是唯一写者。PendSV 不能在两个目标的写入之间抢占。
  const auto mask = __get_PRIMASK();
  __disable_irq();
  target_left_rpm = left_rpm;
  target_right_rpm = right_rpm;
  __set_PRIMASK(mask);
}

volatile std::int64_t left_count{}, right_count{};
volatile std::uint64_t timestamp_us{};

volatile WheelSpeed left_speed_sample{}, right_speed_sample{};
volatile BspStatus wheel_status{BspStatus::NotInitialized};
volatile std::uint32_t wheel_blocks{};
// SWD 读取前后核对相同偶数，排除更新过程中的半帧。
volatile std::uint32_t wheel_sample_version{};

namespace {
// 从定时位置序列重建边沿是本车的选择。BSP 只保证缓冲区的读取窗口。
int Difference(std::uint16_t current, std::uint16_t previous) noexcept {
  const auto delta = static_cast<std::uint16_t>(current - previous);
  return delta < 32768 ? static_cast<int>(delta) : static_cast<int>(delta) - 65536;
}

void TrackStep(EncoderEdgeRun &run, int step, std::uint64_t ticks) noexcept {
  if (step != 1 && step != -1) {
    ++run.faults;
    run.has_edge = false;
    return;
  }
  if (!run.has_edge || run.down != (step < 0)) {
    run.first_ticks = ticks;
    run.periods = 0;
  } else {
    run.previous_ticks = run.last_ticks;
    ++run.periods;
  }
  run.last_ticks = ticks;
  run.down = step < 0;
  run.has_edge = true;
}

EncoderSample DecodeWheelBlock(const EncoderDmaPair::Block &block,
                               const EncoderSpeed &sensor, bool scan) noexcept {
  const auto *data = block.positions;
  auto previous = block.previous;
  auto run = block.IsFirst() || !scan ? EncoderEdgeRun{} : sensor.LastRun();
  const auto size = block.size;
  const auto end_count = data[size - 1];
  for (unsigned i = 0; scan && i < size; ++i) {
    const auto raw = data[i];
    const auto ticks = block.start_ticks + i + 1;
    // 首块以首点定基。仅追踪边沿，格内位置在块末计算。
    if (raw != previous) {
      TrackStep(run, Difference(raw, previous), ticks);
      previous = raw;
    }
  }
  const auto absolute_count = sensor.State().source->GetAbsoluteCount();
  return {absolute_count +
              Difference(end_count, static_cast<std::uint16_t>(absolute_count)),
          run, block.start_ticks + size, scan ? block.sample_hz : 0U};
}

} // namespace

BspStatus MotorApp::ReadWheelDma(EncoderDmaPair &source, EncoderSpeed &left,
                                 EncoderSpeed &right, bool scan, float &interval_s,
                                 std::uint32_t sequence) noexcept {
  const auto *left_encoder = left.State().source;
  const auto *right_encoder = right.State().source;
  if (!left_encoder || !right_encoder)
    return BspStatus::NotInitialized;
  if (!source.Matches(*left_encoder, *right_encoder))
    return BspStatus::InvalidArgument;

  EncoderSample left_sample{}, right_sample{};
  std::int32_t left_delta{}, right_delta{};
  float elapsed_s{};
  bool first{};
  // 两个半区都通过覆盖检查后，再一起推进测速历史。
  const auto status = source.Read(
      [&](const auto &left_block, const auto &right_block) {
        left_sample = DecodeWheelBlock(left_block, left, scan);
        right_sample = DecodeWheelBlock(right_block, right, scan);
        left_delta =
            Difference(static_cast<std::uint16_t>(left_sample.count), left_block.previous);
        right_delta = Difference(static_cast<std::uint16_t>(right_sample.count),
                                 right_block.previous);
        first = left_block.IsFirst();
        elapsed_s = static_cast<float>(left_block.Intervals()) / left_block.sample_hz;
      },
      sequence);
  if (!IsOk(status))
    return status;
  left.Observe(left_sample, left_delta, elapsed_s, first);
  right.Observe(right_sample, right_delta, elapsed_s, first);
  // 首块（含跳拍后重建）没有连续的两个块末点。
  interval_s = first ? 0.f : elapsed_s;
  return BspStatus::Ok;
}

// 起步、换向、丢格或长时间无新格时，回退值由调用者给出。
float MotorApp::WithHold(const EncoderSpeed &sensor, float fresh, float fallback) noexcept {
  const auto &edge = sensor.Edges();
  if (edge.state == EncoderSpeed::EdgeState::Fresh)
    return fresh;
  if (edge.state == EncoderSpeed::EdgeState::NoNewEdge && edge.age_ticks < edge.last_ticks)
    return sensor.State().rpm;
  return fallback;
}

WheelSpeed MotorApp::SelectFeedback(const EncoderSpeed &sensor) noexcept {
  WheelSpeed out{};
  out.state = sensor.Edges().state;
  out.m_rpm = sensor.MRpm();
  out.mt_rpm = sensor.Edges().MtRpm();
  out.feedback_rpm = WithHold(sensor, out.mt_rpm, out.m_rpm);
  return out;
}

namespace {
bool capture_failed{};
std::uint32_t cycles_per_us{}, consumed{};
// DMA 模式由同优先级通道中断发布；直接 CNT 模式仅 TIM3 发布。
// PendSV 屏蔽中断复制一次，序号跨越表示积压，禁止补跑。
struct Release {
  std::uint32_t sequence{}, cycles{};
  BspStatus status{BspStatus::Ok};
};
Release latest{};
// TIM3 更新回调监测采集端进度。PendSV 积压时 DMA 仍会推进此序号。
std::atomic<std::uint32_t> paired{};
std::uint32_t observed{};
unsigned silent_ticks{};

void ReleaseControl(std::uint32_t sequence, BspStatus status) noexcept {
  if (!IsOk(latest.status))
    return;
  latest = {sequence, Hardware::dwt.GetCycleCount(), status};
  if (Board::kUseWheelDma)
    paired.store(sequence, std::memory_order_release);
  RequestPendSV();
}

Release TakeSnapshot(bool *silent = nullptr) noexcept {
  const auto mask = __get_PRIMASK();
  __disable_irq();
  const auto result = latest;
  if (silent)
    *silent = Board::kUseWheelDma && silent_ticks >= 2 && observed == result.sequence;
  __set_PRIMASK(mask);
  return result;
}

const TimerInterface *sample_clock{};
std::uint64_t previous_m_ticks{};

BspStatus Measure(std::uint32_t sequence, float &interval_s) noexcept {
  auto &left = Hardware::left_sensor;
  auto &right = Hardware::right_sensor;
  if (Board::kUseWheelDma)
    return MotorApp::ReadWheelDma(Hardware::wheel_capture, left, right,
                                  Board::kScanWheelTransitions, interval_s, sequence);
  // 直接读 CNT 时，用 TIM3 记录两次实际读取之间的时间。
  const auto now = sample_clock->GetExtendedTicks();
  const auto previous = previous_m_ticks;
  previous_m_ticks = now;
  const float dt = static_cast<float>(now - previous) /
                   (Board::kUpdateHz * static_cast<float>(sample_clock->GetPeriodTicks()));
  interval_s = previous ? dt : 0.f;
  const auto status = previous ? left.Update(dt) : left.RebaseSpeed();
  if (!IsOk(status))
    return status;
  return previous ? right.Update(dt) : right.RebaseSpeed();
}

void CaptureFault(BspStatus status) noexcept {
  // 数据断档后旧目标不得自动恢复驱动。保留故障码直到重新初始化。
  capture_failed = true;
  ++wheel_perf.capture_errors;
  wheel_status = status;
  Hardware::wheel_capture.Disable();
  StopWheels();
}

// 仅 PendSV 推进以下两轮块末观测。
PllSpeedEstimator left_pll{Board::kPllNaturalFrequencyRadPerS},
    right_pll{Board::kPllNaturalFrequencyRadPerS};
InterpolatedSpeedEstimator left_interp, right_interp;
PllSpeedEstimator left_interp_pll{Board::kInterpPllNaturalFrequencyRadPerS},
    right_interp_pll{Board::kInterpPllNaturalFrequencyRadPerS};

WheelSpeed ReadSpeed(EncoderSpeed &sensor, PllSpeedEstimator &pll,
                     InterpolatedSpeedEstimator &interp, PllSpeedEstimator &interp_pll,
                     float interval_s) noexcept {
  auto out = MotorApp::SelectFeedback(sensor);
  const auto count = sensor.Count();
  // 只对绘图基准取余。PLL 始终使用连续计数或位移，跨圈不重置。
  out.raw_turn_count = static_cast<float>(count % Board::kCountsPerTurn);
  float counts_per_s{};
  if (interval_s > 0 &&
      pll.Update(count, interval_s, counts_per_s) == PllSpeedEstimator::Status::Ok) {
    out.pll_rpm = counts_per_s * (60.f / Board::kCountsPerTurn);
    out.pll_turn_count = out.raw_turn_count - pll.PositionResidualCounts();
    out.pll_valid = true;
  } else {
    pll.Reset(count);
  }
  const auto &edge = sensor.Edges();
  // 只有连续的边沿段可以沿用上拍插值位置。
  using EdgeState = EncoderSpeed::EdgeState;
  if (interval_s <= 0 ||
      (edge.state != EdgeState::Fresh && edge.state != EdgeState::NoNewEdge)) {
    interp.Reset();
  } else {
    using Status = InterpolatedSpeedEstimator::Status;
    InterpolatedSpeedEstimator::Observation observation;
    const bool reverse = edge.signed_scale < 0;
    const auto status =
        interp.Update(count, reverse, sensor.LastRun().first_ticks, edge.age_ticks,
                      edge.last_ticks, interval_s, counts_per_s, &observation);
    if (status == Status::Primed || status == Status::Ok) {
      out.interp_position_valid = true;
      out.interp_period_ticks = edge.last_ticks;
      out.interp_age_ticks = edge.age_ticks;
      out.interp_fraction = observation.fraction;
      out.interp_turn_count =
          out.raw_turn_count + (reverse ? -observation.fraction : observation.fraction);
    }
    if (status == Status::Ok) {
      out.interp_delta_count = observation.delta_count;
      out.interp_rpm = counts_per_s * (60.f / Board::kCountsPerTurn);
      out.interp_valid = true;
    }
  }
  // 有效零位移参与递推。换向定基、丢格或断档时切断旧段历史。
  if (out.interp_valid &&
      interp_pll.UpdateDelta(out.interp_delta_count, interval_s, counts_per_s) ==
          PllSpeedEstimator::Status::Ok) {
    out.interp_pll_rpm = counts_per_s * (60.f / Board::kCountsPerTurn);
    out.interp_pll_turn_count = out.interp_turn_count - interp_pll.PositionResidualCounts();
    out.interp_pll_valid = true;
  } else {
    interp_pll.ResetDelta();
  }
  sensor.Publish(out.feedback_rpm);
  return out;
}

void Publish(const WheelSpeed &out, volatile WheelSpeed &sample) noexcept {
  sample.m_rpm = out.m_rpm;
  sample.mt_rpm = out.mt_rpm;
  sample.feedback_rpm = out.feedback_rpm;
  sample.state = out.state;
  sample.pll_rpm = out.pll_rpm;
  sample.pll_turn_count = out.pll_turn_count;
  sample.pll_valid = out.pll_valid;
  sample.interp_rpm = out.interp_rpm;
  sample.interp_valid = out.interp_valid;
  sample.interp_position_valid = out.interp_position_valid;
  sample.raw_turn_count = out.raw_turn_count;
  sample.interp_turn_count = out.interp_turn_count;
  sample.interp_fraction = out.interp_fraction;
  sample.interp_delta_count = out.interp_delta_count;
  sample.interp_period_ticks = out.interp_period_ticks;
  sample.interp_age_ticks = out.interp_age_ticks;
  sample.interp_pll_rpm = out.interp_pll_rpm;
  sample.interp_pll_turn_count = out.interp_pll_turn_count;
  sample.interp_pll_valid = out.interp_pll_valid;
}
} // namespace

BspStatus MotorApp::StartSampling(const TimerInterface &clock) noexcept {
  if (sample_clock)
    return sample_clock == &clock ? BspStatus::Ok : BspStatus::ResourceConflict;
  if (!clock.IsInitialized())
    return BspStatus::NotInitialized;
  cycles_per_us = Hardware::dwt.FrequencyHz() / 1000000U;
  if (!cycles_per_us || Hardware::dwt.FrequencyHz() % 1000000U)
    return BspStatus::InvalidConfiguration;
  sample_clock = &clock;
  if (Board::kUseWheelDma) {
    const auto status = Hardware::wheel_capture.Enable(ReleaseControl);
    if (!IsOk(status)) {
      sample_clock = nullptr;
      return status;
    }
  }
  return BspStatus::Ok;
}

void MotorApp::OnTimerTick() noexcept {
  if (!sample_clock)
    return;
  if (!Board::kUseWheelDma) {
    ReleaseControl(latest.sequence + 1U, BspStatus::Ok);
    return;
  }
  const auto now = paired.load(std::memory_order_acquire);
  if (now != observed) {
    observed = now;
    silent_ticks = 0;
  } else if (silent_ticks < 2 && ++silent_ticks == 2) {
    // 延续原来连续两次通知都无完整数据时的保护。晚到的 DMA IRQ
    // 优先于 PendSV，处理故障前再次核实，避免误判正好卡在边界的块。
    RequestPendSV();
  }
}

namespace {
bool Expired(const Release &job) noexcept {
  const auto current = TakeSnapshot();
  return current.sequence != job.sequence || !IsOk(current.status) ||
         Hardware::dwt.GetCycleCount() - job.cycles >=
             cycles_per_us * (1000000U / Board::kUpdateHz);
}

void Skip() noexcept {
  ++wheel_perf.deadline_misses;
  wheel_status = BspStatus::Timeout;
}

void RunControl(const Release &job, std::uint32_t start) noexcept {
  auto &left = Hardware::left_motor;
  auto &right = Hardware::right_motor;
  if (Expired(job))
    return Skip();

  float interval_s{};
  const auto status = Measure(job.sequence, interval_s);
  if (status == BspStatus::Timeout || status == BspStatus::Busy)
    return Skip(); // 新半区已就绪或当前半区开始覆盖
  if (!IsOk(status))
    return CaptureFault(status);

  const auto left_result =
      ReadSpeed(Hardware::left_sensor, left_pll, left_interp, left_interp_pll, interval_s);
  const auto right_result = ReadSpeed(Hardware::right_sensor, right_pll, right_interp,
                                      right_interp_pll, interval_s);
  const auto speed_cycles = Hardware::dwt.GetCycleCount() - start;
  if (Expired(job))
    return Skip();

  const float left_rpm = target_left_rpm;
  const float right_rpm = target_right_rpm;
  if (!left_speed.AcceptsTarget(left_rpm) || !right_speed.AcceptsTarget(right_rpm)) {
    StopWheels();
  } else if (!sampled) {
    // 启动或停轮后首拍只建立观测。DMA 首块只有 99 个间隔。
    sampled = true;
  } else {
    constexpr float dt_s = 1.f / Board::kUpdateHz;
    std::int16_t left_duty{}, right_duty{};
    if (!left_speed.Update(left_rpm, left_result.feedback_rpm, dt_s, left_duty) ||
        !right_speed.Update(right_rpm, right_result.feedback_rpm, dt_s, right_duty)) {
      StopWheels();
    } else if (Expired(job)) {
      return Skip();
    } else if (!IsOk(left.SetDrive(left_duty)) || !IsOk(right.SetDrive(right_duty))) {
      StopWheels();
    }
  }

  const auto finish = Hardware::dwt.GetCycleCount();
  // 仅 PendSV 写 SWD 观测。时间戳为软件完成时间，不能代替采样时间。
  ++wheel_sample_version;
  timestamp_us = Hardware::dwt.GetTimelineMicroseconds();
  left_count = left.Count();
  right_count = right.Count();
  Publish(left_result, left_speed_sample);
  Publish(right_result, right_speed_sample);
  wheel_status = BspStatus::Ok;
  ++wheel_blocks;
  ++wheel_sample_version;
  wheel_perf.last_sequence = job.sequence;
  wheel_perf.RecordMotor(speed_cycles, finish - start, cycles_per_us);
  wheel_perf.Complete(job.cycles, start, finish, cycles_per_us);
}

} // namespace

#ifdef BC_HW_IRQ_TIMING
TaskTiming motor_irq{};
#endif

void MotorApp::Control() noexcept {
  if (!sample_clock || capture_failed)
    return;
  bool silent{};
  const auto job = TakeSnapshot(&silent);
  if (!IsOk(job.status))
    return CaptureFault(job.status);
  if (silent)
    return CaptureFault(BspStatus::Timeout);
  if (job.sequence == consumed)
    return;
  const auto start = Hardware::dwt.GetCycleCount();
  if (wheel_perf_reset) {
    wheel_perf.Reset();
#ifdef BC_HW_IRQ_TIMING
    motor_irq = {};
#endif
    wheel_perf_reset = 0;
  }
  const auto skipped = job.sequence - consumed - 1U;
  wheel_perf.coalesced += skipped;
  wheel_perf.deadline_misses += skipped;
  consumed = job.sequence;
#ifdef BC_HW_IRQ_TIMING
  InterruptTiming timing(motor_irq, Board::kMotorControlMarker);
#endif
  RunControl(job, start);
}
