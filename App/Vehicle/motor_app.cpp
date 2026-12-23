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
#include "PendSV.hpp"
#include "PllSpeedEstimator.hpp"
#include "SineGenerator.hpp"
#include "WheelPerformance.hpp"
#include "WheelSpeedController.hpp"
#include <atomic>
#include <cstdint>
#include <iterator>

// 保留 SWD 观测名。前台代码通过 SetTargets 一次提交两轮目标。
volatile float target_left_rpm{};
volatile float target_right_rpm{};

namespace {
WheelSpeedController left_speed{Board::kleftSpeed},
    right_speed{Board::krightSpeed};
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

// 可选的手动目标序列

float ep01[15] = {0.f, 30.f,  0.f, 60.f,  0.f, 100.f, 0.f, 150.f,
                  0.f, 200.f, 0.f, 250.f, 0.f, 280.f, 0.f};
float ep01_time[2] = {1.f, 2.f};
// 低速响应

float ep02[13] = {0.f,  5.f,  10.f, 15.f, 20.f, 25.f, 30.f,
                  25.f, 20.f, 15.f, 10.f, 5.f,  0.f};
float ep02_time[1] = {1.0};

// 非零速度阶跃
float ep03[11] = {0.f,   100.f, 110.f, 100.f, 130.f, 100.f,
                  150.f, 100.f, 200.f, 100.f, 0.f};
float ep03_time[1] = {1.0};

// 正反转响应
float ep04[15] = {0.f,  30.f, -30.f, 30.f,  0.f,    0.f,   60.f, -60.f,
                  60.f, 0.f,  0.f,   100.f, -100.f, 100.f, 0.f};
float ep04_time[1] = {1.0};

// 不同频率响应
float ep05_freq[7] = {0.5, 1.f, 2.f, 3.f, 5.f, 8.f, 10.f};
float ep05_amp = 30.f;

// 调试器通过 SWD 写入。0 或无效编号给零目标，1～5 手动选组。
volatile std::uint32_t ep_select{};

void ep_set_target() noexcept {

  // 每段按下标循环使用本组的维持时间（秒），ep01 为 1、2 秒交替。
  struct StepPlan {
    const float *rpm;
    std::size_t count;
    const float *seconds;
    std::size_t time_count;
  };
  static constexpr StepPlan plans[] = {
      {ep01, std::size(ep01), ep01_time, std::size(ep01_time)},
      {ep02, std::size(ep02), ep02_time, std::size(ep02_time)},
      {ep03, std::size(ep03), ep03_time, std::size(ep03_time)},
      {ep04, std::size(ep04), ep04_time, std::size(ep04_time)},
  };
  static std::uint32_t active{};
  static std::size_t index{};
  static std::uint64_t start_us{};

  const auto selected = ep_select;
  const auto now_us = Hardware::dwt.GetTimelineMicroseconds();
  if (selected != active) {
    active = selected;
    index = 0;
    start_us = now_us;
  }

  float rpm = 0.f;
  if (active >= 1 && active <= std::size(plans)) {
    const auto &plan = plans[active - 1];
    // 只追赶本组已过期的段，按计划边界推进，避免调度抖动累积。
    while (index < plan.count) {
      const float seconds = plan.seconds[index % plan.time_count];
      const auto duration_us =
          static_cast<std::uint64_t>(seconds * 1e6f + 0.5f);
      if (now_us - start_us < duration_us) {
        rpm = plan.rpm[index];
        break;
      }
      start_us += duration_us;
      ++index;
    }
  } else if (active == 5) {
    while (index < std::size(ep05_freq)) {
      const float hz = ep05_freq[index];
      const auto duration_us = static_cast<std::uint64_t>(5e6f / hz + 0.5f);
      const auto elapsed_us = now_us - start_us;
      if (elapsed_us < duration_us) {
        // 每个频点从零相位起算，漏拍时仍按该段实际经过时间取样。
        SineGenerator wave({ep05_amp, hz});
        if (!wave.Update(elapsed_us * 1e-6f, rpm))
          rpm = 0.f;
        break;
      }
      start_us += duration_us;
      ++index;
    }
  }
  // 组末保持零目标，直到观察到新的选择。两轮共用同一拍的命令。
  MotorApp::SetTargets(rpm, rpm);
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
int Difference(std::uint16_t a, std::uint16_t b) noexcept {
  auto d = static_cast<std::uint16_t>(a - b);
  return d < 32768 ? int(d) : int(d) - 65536;
}

EncoderSample DecodeWheelBlock(const EncoderDmaPair::Block &block,
                               const EncoderSpeed &sensor, bool scan) noexcept {
  const auto *data = block.positions;
  auto previous = block.previous;
  auto r = block.IsFirst() || !scan ? EncoderEdgeRun{} : sensor.LastRun();
  const auto n = EncoderDmaPair::kBlockSize;
  for (unsigned i = scan ? (block.IsFirst() ? 1 : 0) : n; i < n; ++i) {
    const auto raw = data[i];
    if (raw == previous)
      continue;
    const auto step = Difference(raw, previous);
    previous = raw;
    if (step != 1 && step != -1) {
      ++r.faults;
      r.has_edge = false;
      continue;
    }
    const auto time = block.start_ticks + i + 1;
    if (!r.has_edge || r.down != (step < 0)) {
      r.first_ticks = time;
      r.periods = 0;
    } else {
      r.previous_ticks = r.last_ticks;
      ++r.periods;
    }
    r.last_ticks = time;
    r.down = step < 0;
    r.has_edge = true;
  }
  const auto now = sensor.State().source->GetAbsoluteCount();
  const auto end = data[n - 1];
  return {now + Difference(end, static_cast<std::uint16_t>(now)), r,
          block.start_ticks + n, scan ? EncoderDmaPair::kSampleHz : 0U};
}

BspStatus ReadDma(EncoderDmaPair &source, EncoderSpeed &left,
                  EncoderSpeed &right, bool scan, std::uint32_t sequence,
                  float &interval_s) noexcept {
  const auto *l = left.State().source;
  const auto *r = right.State().source;
  if (!l || !r)
    return BspStatus::NotInitialized;
  if (!source.Matches(*l, *r))
    return BspStatus::InvalidArgument;

  EncoderSample a{}, b{};
  std::int32_t dl{}, dr{};
  float elapsed{};
  bool first{};
  const auto status = source.Read([&](const auto &x, const auto &y) {
    a = DecodeWheelBlock(x, left, scan);
    b = DecodeWheelBlock(y, right, scan);
    dl = Difference(static_cast<std::uint16_t>(a.count), x.previous);
    dr = Difference(static_cast<std::uint16_t>(b.count), y.previous);
    first = x.IsFirst();
    elapsed = static_cast<float>(x.Intervals()) / EncoderDmaPair::kSampleHz;
  }, sequence);
  if (!IsOk(status))
    return status;
  left.Observe(a, dl, elapsed, first);
  right.Observe(b, dr, elapsed, first);
  // 首块（含跳拍后重建）没有连续的两个块末点。
  interval_s = first ? 0.f : elapsed;
  return BspStatus::Ok;
}
} // namespace

BspStatus MotorApp::ReadWheelDma(EncoderDmaPair &source, EncoderSpeed &left,
                                 EncoderSpeed &right, bool scan,
                                 std::uint32_t sequence) noexcept {
  float interval_s{};
  return ReadDma(source, left, right, scan, sequence, interval_s);
}
// 起步、换向、丢格或长时间无新格时，回退值由调用者给出。
float MotorApp::WithHold(const EncoderSpeed &sensor, float fresh,
                         float fallback) noexcept {
  const auto &edge = sensor.Edges();
  if (edge.state == EncoderSpeed::EdgeState::Fresh)
    return fresh;
  if (edge.state == EncoderSpeed::EdgeState::NoNewEdge &&
      edge.age_ticks < edge.last_ticks)
    return sensor.State().rpm;
  return fallback;
}

// 正式应用只取 M/T 和回退所需的 M。需要观察 T 时独立添加一行即可。
WheelSpeed MotorApp::SelectFeedback(const EncoderSpeed &sensor) noexcept {
  WheelSpeed out{};
  out.state = sensor.Edges().state;
  out.m_rpm = sensor.MRpm();
  out.mt_rpm = sensor.Edges().MtRpm();
  out.feedback_rpm = WithHold(sensor, out.mt_rpm, out.m_rpm);
  return out;
}

namespace {
// 仅复现原四组性能实验。正常路径直接调用 SelectFeedback。
std::uint32_t experiment = kUseVehicleSetup;
bool use_dma{}, scan_transitions{};
bool capture_failed{};
std::uint32_t cycles_per_us{}, consumed{};
// DMA 模式由同优先级通道中断发布；直接 CNT 模式仅 TIM3 发布。
// PendSV 屏蔽中断复制一次，序号跨越表示积压，禁止补跑。
struct Release {
  std::uint32_t sequence{}, cycles{};
  BspStatus status{BspStatus::Ok};
};
Release latest{};
// TIM3 只监测采集端进度。PendSV 积压时 DMA 仍会推进此序号。
std::atomic<std::uint32_t> paired{};
std::uint32_t observed{};
unsigned silent_ticks{};

void ReleaseControl(std::uint32_t sequence, BspStatus status) noexcept {
  if (!IsOk(latest.status))
    return;
  latest = {sequence, Hardware::dwt.GetCycleCount(), status};
  if (use_dma)
    paired.store(sequence, std::memory_order_release);
  RequestPendSV();
}

Release TakeSnapshot(bool *silent = nullptr) noexcept {
  const auto mask = __get_PRIMASK();
  __disable_irq();
  const auto result = latest;
  if (silent)
    *silent = use_dma && silent_ticks >= 2 && observed == result.sequence;
  __set_PRIMASK(mask);
  return result;
}

const TimerInterface *sample_clock{};
std::uint64_t previous_m_ticks{};

BspStatus Measure(std::uint32_t sequence, float &interval_s) noexcept {
  auto &left = Hardware::left_sensor;
  auto &right = Hardware::right_sensor;
  if (use_dma)
    return ReadDma(Hardware::wheel_capture, left, right, scan_transitions,
                   sequence, interval_s);
  // 纯 M 基线不启用 DMA，按 PendSV 实际采样间隔读两个计数器。
  // 直接读 CNT 时，用 TIM3 记录两次实际读取之间的时间。
  const auto now = sample_clock->GetExtendedTicks();
  const auto previous = previous_m_ticks;
  previous_m_ticks = now;
  const float dt =
      static_cast<float>(now - previous) /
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

// 连续临界阻尼，初选自然角频率 40 rad/s。仅 PendSV 推进两轮观测。
constexpr PllSpeedEstimator::Config kPllConfig{80.f, 1600.f};
PllSpeedEstimator left_pll{kPllConfig}, right_pll{kPllConfig};

WheelSpeed ReadSpeed(EncoderSpeed &sensor, PllSpeedEstimator &pll,
                     float interval_s) noexcept {
  WheelSpeed out{};
  if (experiment == kUseVehicleSetup) {
    out = MotorApp::SelectFeedback(sensor);
    float counts_per_s{};
    if (interval_s > 0 &&
        pll.Update(sensor.Count(), interval_s, counts_per_s) ==
            PllSpeedEstimator::Status::Ok) {
      out.pll_rpm = counts_per_s * (60.f / Board::kCountsPerTurn);
      out.pll_valid = true;
    } else {
      pll.Reset(sensor.Count());
    }
  } else {
    // 实验 0、3 只取 M。实验 1、2 同时计算三项以保持对照工作量相同。
    out.state = sensor.Edges().state;
    out.m_rpm = use_dma ? sensor.MRpm() : sensor.SpeedRpm();
    out.feedback_rpm = out.m_rpm;
    if (experiment == 1 || experiment == 2) {
      out.t_rpm = sensor.Edges().TRpm();
      out.mt_rpm = sensor.Edges().MtRpm();
      if (experiment == 2)
        out.feedback_rpm = MotorApp::WithHold(sensor, out.mt_rpm, out.m_rpm);
    }
  }
  sensor.Publish(out.feedback_rpm);
  return out;
}

void Publish(const WheelSpeed &out, volatile WheelSpeed &sample) noexcept {
  sample.m_rpm = out.m_rpm;
  sample.t_rpm = out.t_rpm;
  sample.mt_rpm = out.mt_rpm;
  sample.feedback_rpm = out.feedback_rpm;
  sample.state = out.state;
  sample.pll_rpm = out.pll_rpm;
  sample.pll_valid = out.pll_valid;
}
} // namespace

BspStatus MotorApp::StartSampling(const TimerInterface &clock) noexcept {
  if (sample_clock)
    return sample_clock == &clock ? BspStatus::Ok : BspStatus::ResourceConflict;
  if (!clock.IsInitialized())
    return BspStatus::NotInitialized;
  const auto request = wheel_mode_request;
  if (request != kUseVehicleSetup && request > 3)
    return BspStatus::InvalidArgument;
  cycles_per_us = Hardware::dwt.FrequencyHz() / 1000000U;
  if (!cycles_per_us || Hardware::dwt.FrequencyHz() % 1000000U)
    return BspStatus::InvalidConfiguration;
  use_dma = request == kUseVehicleSetup ? Board::kUseWheelDma : request != 0;
  scan_transitions =
      request == kUseVehicleSetup ? Board::kScanWheelTransitions : request != 3;
  experiment = request;
  wheel_perf.mode = request;
  sample_clock = &clock;
  if (use_dma) {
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
  if (!use_dma) {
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
  const auto left_result = ReadSpeed(Hardware::left_sensor, left_pll, interval_s);
  const auto right_result = ReadSpeed(Hardware::right_sensor, right_pll, interval_s);
  const auto speed_cycles = Hardware::dwt.GetCycleCount() - start;
  if (Expired(job))
    return Skip();

  const float l = target_left_rpm, r = target_right_rpm;
  if (!left_speed.AcceptsTarget(l) || !right_speed.AcceptsTarget(r)) {
    StopWheels();
  } else if (!sampled) {
    // 启动或停轮后首拍只建立观测。DMA 首块只有 99 个间隔。
    sampled = true;
  } else {
    constexpr float dt_s = 1.f / Board::kUpdateHz;
    std::int16_t left_out{}, right_out{};
    if (!left_speed.Update(l, left_result.feedback_rpm, dt_s, left_out) ||
        !right_speed.Update(r, right_result.feedback_rpm, dt_s, right_out)) {
      StopWheels();
    } else {
      if (Expired(job))
        return Skip();
      if (!IsOk(left.SetDrive(left_out)) || !IsOk(right.SetDrive(right_out)))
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
