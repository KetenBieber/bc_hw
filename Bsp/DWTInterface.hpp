/**
 * @file DWTInterface.hpp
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

#pragma once

#include "BspStatus.hpp"
#include "stm32f1xx_hal.h"

#include <cstdint>

/**
 * @brief Cortex-M3 DWT cycle-counter wrapper for STM32F103.
 *
 * 在时钟配置完Init
 *
 * 注意DWT的CYCCNT只有32位，而且溢出时没有更新中断回调提醒机制
 * 因此最大计数范围32bit(4294967296) x 1/72000000 = 59.6523秒
 * 类中维护DWT的64消圈是CaptureCycleCount(),用户需要主动的去调用包含CaptureCycleCount()的接口来维持一下计数器
 * GetCycleCount64()
 * GetDeltaSeconds()
 * GetDeltaSecondsDouble()
 * GetSystemTime()
 * GetTimelineSeconds()
 * GetTimelineMilliseconds()
 * GetTimelineMicroseconds()
 *
 * Timeline方法适合做什么？可以做日志时间戳、测量代码耗时、记录事件发生时间、整数微秒记时
 *
 */
class DWTInterface final {
public:
  struct TimeUnit {
    std::uint64_t seconds;
    std::uint16_t milliseconds;
    std::uint16_t microseconds;
  };

  DWTInterface() noexcept = default;

  DWTInterface(const DWTInterface &) = delete;
  DWTInterface &operator=(const DWTInterface &) = delete;
  DWTInterface(DWTInterface &&) = delete;
  DWTInterface &operator=(DWTInterface &&) = delete;

  /**
   * @brief Enables and resets CYCCNT and establishes a new time origin.
   * @param cpu_frequency_hz Core clock frequency in Hz. Pass 0 to use HCLK.
   * @return Ok on success. A different frequency while running returns Busy.
   */
  [[nodiscard]] BspStatus Init(std::uint32_t cpu_frequency_hz = 0U) noexcept;

  [[nodiscard]] bool IsInitialized() const noexcept;

  [[nodiscard]] std::uint32_t GetCycleCount() const noexcept;
  [[nodiscard]] std::uint32_t FrequencyHz() const noexcept {
    return initialized_ ? cpu_frequency_hz_ : 0U;
  }

  // 扩展时间读取和延时会重开调试器关闭的计数使能，不补算停计时间。
  // GetCycleCount() 仅取原始值。硬件时钟必须可用。
  [[nodiscard]] std::uint64_t GetCycleCount64() noexcept;

  /**
   * @brief Returns seconds elapsed since last_cycle and updates last_cycle.
   *
   * The elapsed interval must be shorter than one 32-bit CYCCNT wrap.
   */
  [[nodiscard]] float GetDeltaSeconds(std::uint32_t &last_cycle) noexcept;

  /** Double-precision variant of GetDeltaSeconds(). */
  [[nodiscard]] double GetDeltaSecondsDouble(std::uint32_t &last_cycle) noexcept;

  [[nodiscard]] TimeUnit GetSystemTime() noexcept;

  [[nodiscard]] double GetTimelineSeconds() noexcept;

  [[nodiscard]] double GetTimelineMilliseconds() noexcept;

  [[nodiscard]] std::uint64_t GetTimelineMicroseconds() noexcept;

  /** Busy-waits for the requested number of seconds. */
  void DelaySeconds(float seconds) const noexcept;

  /** Busy-waits for the requested number of milliseconds. */
  void DelayMilliseconds(std::uint32_t milliseconds) const noexcept;

  /** Busy-waits for the requested number of microseconds. */
  void DelayMicroseconds(std::uint32_t microseconds) const noexcept;

private:
  /** Captures raw and extended counts while protecting shared wrap state. */
  [[nodiscard]] std::uint64_t
  CaptureCycleCount(std::uint32_t *raw_count = nullptr) noexcept;

  void BusyWaitCycles(std::uint64_t cycles) const noexcept;

  std::uint32_t cpu_frequency_hz_{0U};
  std::uint32_t last_cycle_count_{0U};
  std::uint32_t wrap_count_{0U};
  bool initialized_{false};
};
