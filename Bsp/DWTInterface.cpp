/**
 * @file DWTInterface.cpp
 * @author Keten (2863861004@qq.com)
 * @brief 适用于Cortex-M3内核的DWT c++接口
 * @version 0.1
 * @date 2026-08-06
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#include "DWTInterface.hpp"

#include <limits>

namespace {
// 调试器脱离可能关闭跟踪时钟。仅在本对象已初始化后恢复计数，
// 保留 CYCCNT 和其他调试位，停计期间的时间无法补回。
void EnsureCycleCounterRunning() noexcept {
  if (!(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk)) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    __DSB();
  }
  if (!(DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk)) {
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    __DSB();
    __ISB();
  }
}
} // namespace

BspStatus DWTInterface::Init(std::uint32_t cpu_frequency_hz) noexcept {

  if (cpu_frequency_hz == 0U) {
    cpu_frequency_hz = HAL_RCC_GetHCLKFreq();
  }

  if (cpu_frequency_hz == 0U) {
    return BspStatus::InvalidConfiguration;
  }
  if (IsInitialized())
    return cpu_frequency_hz == cpu_frequency_hz_ ? BspStatus::Ok
                                                 : BspStatus::Busy;

  // Cortex-M3 requires trace access before the DWT registers can be used.
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  __DSB();

  if ((DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) != 0U) {
    return BspStatus::HardwareError;
  }

  DWT->CTRL &= ~DWT_CTRL_CYCCNTENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  __DSB();
  __ISB();

  if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U) {
    return BspStatus::HardwareError;
  }

  cpu_frequency_hz_ = cpu_frequency_hz;
  wrap_count_ = 0U;
  last_cycle_count_ = DWT->CYCCNT;
  initialized_ = true;
  return BspStatus::Ok;
}

bool DWTInterface::IsInitialized() const noexcept {
  return initialized_ && ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U);
}

std::uint32_t DWTInterface::GetCycleCount() const noexcept {
  return initialized_ ? DWT->CYCCNT : 0U;
}

std::uint64_t DWTInterface::GetCycleCount64() noexcept {
  return CaptureCycleCount();
}

float DWTInterface::GetDeltaSeconds(std::uint32_t &last_cycle) noexcept {
  if (!initialized_) {
    return 0.0F;
  }

  std::uint32_t current_cycle = 0U;
  (void)CaptureCycleCount(&current_cycle);

  const std::uint32_t elapsed_cycles = current_cycle - last_cycle;
  last_cycle = current_cycle;

  return static_cast<float>(elapsed_cycles) /
         static_cast<float>(cpu_frequency_hz_);
}

double DWTInterface::GetDeltaSecondsDouble(std::uint32_t &last_cycle) noexcept {
  if (!initialized_) {
    return 0.0;
  }

  std::uint32_t current_cycle = 0U;
  (void)CaptureCycleCount(&current_cycle);

  const std::uint32_t elapsed_cycles = current_cycle - last_cycle;
  last_cycle = current_cycle;

  return static_cast<double>(elapsed_cycles) /
         static_cast<double>(cpu_frequency_hz_);
}

DWTInterface::TimeUnit DWTInterface::GetSystemTime() noexcept {
  const std::uint64_t total_microseconds = GetTimelineMicroseconds();
  const std::uint64_t seconds = total_microseconds / 1000000ULL;
  const std::uint64_t remainder = total_microseconds % 1000000ULL;

  return TimeUnit{seconds, static_cast<std::uint16_t>(remainder / 1000ULL),
                  static_cast<std::uint16_t>(remainder % 1000ULL)};
}

double DWTInterface::GetTimelineSeconds() noexcept {
  if (!initialized_) {
    return 0.0;
  }

  return static_cast<double>(CaptureCycleCount()) /
         static_cast<double>(cpu_frequency_hz_);
}

double DWTInterface::GetTimelineMilliseconds() noexcept {
  if (!initialized_) {
    return 0.0;
  }

  const std::uint64_t cycles = CaptureCycleCount();
  const std::uint64_t whole_seconds = cycles / cpu_frequency_hz_;
  const std::uint64_t remainder_cycles = cycles % cpu_frequency_hz_;

  return static_cast<double>(whole_seconds) * 1000.0 +
         static_cast<double>(remainder_cycles) * 1000.0 /
             static_cast<double>(cpu_frequency_hz_);
}

std::uint64_t DWTInterface::GetTimelineMicroseconds() noexcept {
  if (!initialized_) {
    return 0U;
  }

  const std::uint64_t cycles = CaptureCycleCount();
  const std::uint64_t whole_seconds = cycles / cpu_frequency_hz_;
  const std::uint64_t remainder_cycles = cycles % cpu_frequency_hz_;

  // Split quotient/remainder to avoid overflowing cycles * 1,000,000.
  return whole_seconds * 1000000ULL +
         (remainder_cycles * 1000000ULL) / cpu_frequency_hz_;
}

void DWTInterface::DelaySeconds(float seconds) const noexcept {
  if (!initialized_ || !(seconds > 0.0F)) {
    return;
  }

  const double target_cycles =
      static_cast<double>(seconds) * static_cast<double>(cpu_frequency_hz_);

  if (target_cycles >=
      static_cast<double>(std::numeric_limits<std::uint64_t>::max())) {
    return;
  }

  BusyWaitCycles(static_cast<std::uint64_t>(target_cycles + 0.999999));
}

void DWTInterface::DelayMilliseconds(
    std::uint32_t milliseconds) const noexcept {
  if (!initialized_ || (milliseconds == 0U)) {
    return;
  }

  const std::uint64_t scaled_cycles =
      static_cast<std::uint64_t>(cpu_frequency_hz_) * milliseconds;
  BusyWaitCycles((scaled_cycles + 999ULL) / 1000ULL);
}

void DWTInterface::DelayMicroseconds(
    std::uint32_t microseconds) const noexcept {
  if (!initialized_ || (microseconds == 0U)) {
    return;
  }

  const std::uint64_t scaled_cycles =
      static_cast<std::uint64_t>(cpu_frequency_hz_) * microseconds;
  BusyWaitCycles((scaled_cycles + 999999ULL) / 1000000ULL);
}

std::uint64_t
DWTInterface::CaptureCycleCount(std::uint32_t *raw_count) noexcept {
  if (!initialized_) {
    if (raw_count != nullptr) {
      *raw_count = 0U;
    }
    return 0U;
  }

  // The short critical section makes wrap state consistent across task/ISR
  // callers on this single-core Cortex-M3. NMI must not call this interface.
  EnsureCycleCounterRunning();
  const std::uint32_t saved_primask = __get_PRIMASK();
  __disable_irq();

  const std::uint32_t current_cycle = DWT->CYCCNT;
  if (current_cycle < last_cycle_count_) {
    ++wrap_count_;
  }
  last_cycle_count_ = current_cycle;

  const std::uint64_t extended_cycles =
      (static_cast<std::uint64_t>(wrap_count_) << 32U) | current_cycle;

  __set_PRIMASK(saved_primask);

  if (raw_count != nullptr) {
    *raw_count = current_cycle;
  }

  return extended_cycles;
}

void DWTInterface::BusyWaitCycles(std::uint64_t cycles) const noexcept {
  // Each chunk stays below half the 32-bit range, so modular subtraction is
  // unambiguous even when CYCCNT wraps during the delay.
  constexpr std::uint32_t max_chunk =
      std::numeric_limits<std::uint32_t>::max() / 2U;

  while (cycles != 0U) {
    EnsureCycleCounterRunning();
    const std::uint32_t chunk =
        (cycles > max_chunk) ? max_chunk : static_cast<std::uint32_t>(cycles);
    const std::uint32_t start_cycle = DWT->CYCCNT;

    while (static_cast<std::uint32_t>(DWT->CYCCNT - start_cycle) < chunk) {
      EnsureCycleCounterRunning();
    }

    cycles -= chunk;
  }
}
