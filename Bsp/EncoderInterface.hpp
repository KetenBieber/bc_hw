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
#include "tim.h"

/**
 * @brief Runtime wrapper for a timer configured by CubeMX in encoder mode.
 *
 * CubeMX must configure the timer encoder mode, both GPIO channels, input
 * polarity/filtering, prescaler, ARR and the timer IRQ before Init() is called.
 * The generated IRQ handler must call HAL_TIM_IRQHandler(). One hardware timer
 * may be owned by only one EncoderInstance, and no other module may start that
 * timer or modify CNT while the instance is in use.
 *
 * 使用编码器模式推荐将ARR设置为最大
 */
class EncoderInstance final {
public:
  /**
   * @brief Stores the HAL handle without touching the peripheral.
   *
   * This constructor is safe for global objects. Init() must be called after
   * the corresponding MX_TIMx_Init().
   */
  explicit EncoderInstance(TIM_HandleTypeDef *htim) noexcept;

  EncoderInstance(const EncoderInstance &) = delete;
  EncoderInstance &operator=(const EncoderInstance &) = delete;
  EncoderInstance(EncoderInstance &&) = delete;
  EncoderInstance &operator=(EncoderInstance &&) = delete;

  /** Must be called after the corresponding MX_TIMx_Init(). */
  [[nodiscard]] BspStatus Init() noexcept;

  [[nodiscard]] BspStatus Start() noexcept;

  [[nodiscard]] BspStatus Stop() noexcept;

  /** Returns the continuous count accumulated since Init(). */
  [[nodiscard]] std::int64_t GetAbsoluteCount() const noexcept;

  /** Returns the continuous count relative to the software zero. */
  [[nodiscard]] std::int64_t GetCount() const noexcept;

  /** Returns the timer's raw CNT register. */
  [[nodiscard]] std::uint32_t GetRawCount() const noexcept;

  /** Defines the current position as zero without modifying CNT. */
  void SetZero() noexcept;

private:
  static void RouteUpdate(void *context) noexcept;
  void OnUpdateInterrupt() noexcept;

  [[nodiscard]] std::int64_t ReadExtendedCount() const noexcept;

  TIM_HandleTypeDef *htim_{nullptr};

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
              "EncoderInstance requires lock-free int32 atomics");
