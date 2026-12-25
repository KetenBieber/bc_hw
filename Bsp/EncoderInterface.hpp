/**
 * @file EncoderInterface.hpp
 * @author Keten (2863861004@qq.com)
 * @brief 编码器实现接口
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

#include <atomic>
#include <cstdint>

#include "BspStatus.hpp"
#include "stm32f1xx_ll_tim.h"

/**
 * @brief Runtime wrapper for a timer configured by CubeMX in encoder mode.
 *
 * CubeMX must configure the timer encoder mode, both GPIO channels, input
 * polarity/filtering, prescaler, ARR and the timer IRQ before Init() is called.
 * The generated IRQ handler must call OnInterrupt(). One hardware timer
 * may be owned by only one EncoderInterface, and no other module may start that
 * timer or modify CNT while the instance is in use.
 *
 * Read from the foreground, never by preempting the update handler.
 * UIF records only one wrap. Service it before another wrap or reversal.
 * 使用编码器模式推荐将ARR设置为最大
 */
class EncoderInterface final {
public:
  /**
   * @brief Stores the timer address without touching the peripheral.
   *
   * This constructor is safe for global objects. Init() must be called after
   * the corresponding MX_TIMx_Init().
   */
  explicit EncoderInterface(TIM_TypeDef *timer) noexcept;

  // DMA 采集期间可读 CNT，停表前必须先关闭捕获。
  [[nodiscard]] bool IsCapturing() const noexcept {
    return started_ && (timer_->CCER & TIM_CCER_CC3E) &&
           (timer_->CCMR2 & TIM_CCMR2_CC3S) == TIM_CCMR2_CC3S;
  }

  EncoderInterface(const EncoderInterface &) = delete;
  EncoderInterface &operator=(const EncoderInterface &) = delete;
  EncoderInterface(EncoderInterface &&) = delete;
  EncoderInterface &operator=(EncoderInterface &&) = delete;

  /** Must be called after the corresponding MX_TIMx_Init(). */
  [[nodiscard]] BspStatus Init() noexcept;

  // Foreground only. Repeated Init/Start/Stop preserve state.
  ~EncoderInterface();
  [[nodiscard]] BspStatus DeInit() noexcept;
  [[nodiscard]] bool IsInitialized() const noexcept { return initialized_; }
  [[nodiscard]] bool IsRunning() const noexcept { return started_; }
  [[nodiscard]] BspStatus Start() noexcept;

  [[nodiscard]] BspStatus Stop() noexcept;
  void OnInterrupt() noexcept;

  /** Returns the continuous count accumulated since Init(). */
  [[nodiscard]] std::int64_t GetAbsoluteCount() const noexcept;

  /** Returns the continuous count relative to the software zero. */
  [[nodiscard]] std::int64_t GetCount() const noexcept;

  /** Returns the timer's raw CNT register. */
  [[nodiscard]] std::uint32_t GetRawCount() const noexcept;

  /** Defines the current position as zero without modifying CNT. */
  void SetZero() noexcept;

private:
  friend class EncoderDmaPair; // 仅采集器需要访问 timer_ 配置 CH3。
  void OnUpdateInterrupt() noexcept;
  [[nodiscard]] std::int64_t ReadExtendedCount() const noexcept;

  TIM_TypeDef *timer_{nullptr};
  /** ARR + 1, captured only by Init() after CubeMX initialized the timer. */
  std::uint64_t counter_period_{0};

  /** 原子变量，将会被两个执行上下文访问 —— TIM ISR修改/主循环控制任务读取 */
  std::atomic<std::int32_t> wrap_count_{0};

  /**
   * Absolute extended count corresponding to the software zero.
   * SetZero() and GetCount() must be called from the same Module/control task.
   */
  std::int64_t zero_offset_{0};

  bool initialized_{false};
  bool started_{false};
};

static_assert(std::atomic<std::int32_t>::is_always_lock_free,
              "EncoderInterface requires lock-free int32 atomics");
