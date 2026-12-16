/**
 * @file TimerInterface.hpp
 * @author Keten (2863861004@qq.com)
 * @brief 经典定时器event接口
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
 * @brief Runtime wrapper for a CubeMX-configured basic timer update event.
 *
 * The constructor only stores addresses and is safe for global objects. Call
 * Init() after MX_TIMx_Init(), then Start(). The user callback executes in the
 * timer ISR and must not block, allocate memory or perform heavy processing.
 */
class TimerInterface final {
public:
  using UpdateCallback = void (*)(void *context) noexcept;

  explicit TimerInterface(TIM_HandleTypeDef *htim,
                          UpdateCallback callback = nullptr,
                          void *context = nullptr) noexcept;

  TimerInterface(const TimerInterface &) = delete;
  TimerInterface &operator=(const TimerInterface &) = delete;
  TimerInterface(TimerInterface &&) = delete;
  TimerInterface &operator=(TimerInterface &&) = delete;

  /** After MX init, before Start. Requires a free-running internal up-counter.
   */
  [[nodiscard]] BspStatus
  ValidateUpdateRate(std::uint32_t expected_hz) const noexcept;

  /** Registers this instance with the shared TIM update router. */
  [[nodiscard]] BspStatus Init() noexcept;

  // Foreground only. Repeated Init/Start/Stop preserve state.
  ~TimerInterface();
  [[nodiscard]] BspStatus DeInit() noexcept;
  [[nodiscard]] bool IsInitialized() const noexcept { return initialized_; }
  [[nodiscard]] bool IsRunning() const noexcept { return started_; }
  [[nodiscard]] BspStatus Start() noexcept;

  [[nodiscard]] BspStatus Stop() noexcept;

  [[nodiscard]] std::uint32_t GetRawCount() const noexcept;

  [[nodiscard]] std::uint64_t GetPeriodTicks() const noexcept;

private:
  // RouteUpdate设计为static，为何？——
  // 普通成员函数实际上隐含一个this参数，不能被转换为void
  // (*)(void*),不能被传入到TimUpdateRouter
  static void RouteUpdate(void *context) noexcept;
  void OnUpdateInterrupt() noexcept;

  TIM_HandleTypeDef *htim_{nullptr};
  UpdateCallback callback_{nullptr};
  void *callback_context_{nullptr};
  bool initialized_{false};
  bool started_{false};
};
