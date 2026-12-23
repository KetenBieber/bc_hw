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
 * may be owned by only one EncoderInterface, and no other module may start that
 * timer or modify CNT while the instance is in use.
 *
 * Read from the foreground, never by preempting HAL's update handler.
 * UIF records only one wrap. Service it before another wrap or reversal.
 * 使用编码器模式推荐将ARR设置为最大
 */
class EncoderInterface final {
public:
  /**
   * @brief Stores the HAL handle without touching the peripheral.
   *
   * This constructor is safe for global objects. Init() must be called after
   * the corresponding MX_TIMx_Init().
   */
  explicit EncoderInterface(TIM_HandleTypeDef *htim) noexcept;

  // 仅限 BSP 扩展在前台借用空闲通道。借用期间禁止停表，先释放再 Stop。
  using CompareCallback = void (*)(void *) noexcept;
  [[nodiscard]] TIM_HandleTypeDef *BorrowChannels(void *owner,
      CompareCallback compare = nullptr) noexcept;
  void ReleaseChannels(const void *owner) noexcept;
  bool ChannelsBusy() const noexcept { return channel_owner_ != nullptr; }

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

  /** Returns the continuous count accumulated since Init(). */
  [[nodiscard]] std::int64_t GetAbsoluteCount() const noexcept;

  /** Returns the continuous count relative to the software zero. */
  [[nodiscard]] std::int64_t GetCount() const noexcept;

  /** Returns the timer's raw CNT register. */
  [[nodiscard]] std::uint32_t GetRawCount() const noexcept;

  /** Defines the current position as zero without modifying CNT. */
  void SetZero() noexcept;

private:
  void *channel_owner_{};
  CompareCallback compare_{};
  static void RouteUpdate(void *context) noexcept;
  void OnUpdateInterrupt() noexcept;
  static void RouteCompare(void *context) noexcept;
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
              "EncoderInterface requires lock-free int32 atomics");
