/**
 * @file TimUpdateRouter.hpp
 * @author Keten (2863861004@qq.com)
 * @brief 将HAL Update回调路由到对应的对象（编码器or定时）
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

#include "stm32f1xx_hal.h"

#include <cstddef>
#include <cstdint>

/**
 * @brief Routes HAL timer update and optional CC3/CC4 position compare events
 * to one owner per TIM peripheral.
 *
 */
class TimUpdateRouter final {
public:
  // 声明noexcept显式约束回调不会通过异常离开（但其实已经添加了编译选项不开启异常）
  using Callback = void (*)(void *context) noexcept;

  TimUpdateRouter() = delete;

  /**
   * @return true if bound, or already bound to the same owner and callback.
   */
  [[nodiscard]] static bool Bind(TIM_HandleTypeDef *htim, void *context,
                                 Callback callback,
                                 Callback compare = nullptr) noexcept;

  // Exclusive timer owner without update interrupts (e.g. PWM).
  [[nodiscard]] static bool Reserve(TIM_HandleTypeDef *htim,
                                    void *owner) noexcept;

  /** Removes a binding only when both the timer and owner match. */
  [[nodiscard]] static bool Unbind(TIM_HandleTypeDef *htim,
                                   const void *context) noexcept;

  // Both callbacks share the existing timer owner and slot.
  static void Dispatch(TIM_HandleTypeDef *htim, bool compare = false) noexcept;

private:
  static bool Claim(TIM_HandleTypeDef *, void *, Callback, Callback) noexcept;
  struct Slot {
    TIM_TypeDef *instance{nullptr};
    void *context{nullptr};
    Callback callback{nullptr};
    Callback compare{nullptr};
  };

  // stm32f103c8t6只有4路定时器
  static constexpr std::size_t kSlotCount{4U};
  static Slot slots_[kSlotCount];
};
