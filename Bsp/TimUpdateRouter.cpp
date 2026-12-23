/**
 * @file TimUpdateRouter.cpp
 * @author Keten (2863861004@qq.com)
 * @brief
 * @version 0.1
 * @date 2026-08-06
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#include "TimUpdateRouter.hpp"

TimUpdateRouter::Slot TimUpdateRouter::slots_[TimUpdateRouter::kSlotCount]{};

// 绑定定时器和回调，细节关闭中断操作，因为Router可能正在ISR中读取Slot，而主线程同时修改Slot，设置临界区
bool TimUpdateRouter::Bind(TIM_HandleTypeDef *htim, void *context,
                           Callback callback, Callback compare) noexcept {
  return callback && Claim(htim, context, callback, compare);
}

bool TimUpdateRouter::Reserve(TIM_HandleTypeDef *htim, void *owner) noexcept {
  return Claim(htim, owner, nullptr, nullptr);
}

bool TimUpdateRouter::Claim(TIM_HandleTypeDef *htim, void *context,
                            Callback callback, Callback compare) noexcept {
  if (!htim || !htim->Instance || !context) {
    return false;
  }

  // 读出当前中断屏蔽状态
  const std::uint32_t saved_primask = __get_PRIMASK();
  // 临时关闭可屏蔽中断
  __disable_irq();

  bool bound = false;
  Slot *empty_slot = nullptr;

  for (Slot &slot : slots_) {
    if (slot.instance == htim->Instance) {
      bound = (slot.context == context) && (slot.callback == callback) &&
              (slot.compare == compare);
      empty_slot = nullptr;
      break;
    }

    if ((empty_slot == nullptr) && (slot.instance == nullptr)) {
      empty_slot = &slot;
    }
  }

  if (!bound && (empty_slot != nullptr)) {
    empty_slot->context = context;
    empty_slot->callback = callback;
    empty_slot->compare = compare;
    empty_slot->instance = htim->Instance;
    bound = true;
  }

  // 把中断状态恢复成刚进入的样子
  __set_PRIMASK(saved_primask);
  return bound;
}

bool TimUpdateRouter::Unbind(TIM_HandleTypeDef *htim,
                             const void *context) noexcept {
  if ((htim == nullptr) || (htim->Instance == nullptr) ||
      (context == nullptr)) {
    return false;
  }

  const std::uint32_t saved_primask = __get_PRIMASK();
  __disable_irq();

  bool removed = false;
  for (Slot &slot : slots_) {
    if ((slot.instance == htim->Instance) && (slot.context == context)) {
      slot.callback = nullptr;
      slot.compare = nullptr;
      slot.context = nullptr;
      slot.instance = nullptr;
      removed = true;
      break;
    }
  }

  __set_PRIMASK(saved_primask);
  return removed;
}

void TimUpdateRouter::Dispatch(TIM_HandleTypeDef *htim, bool compare) noexcept {
  if ((htim == nullptr) || (htim->Instance == nullptr)) {
    return;
  }

  for (const Slot &slot : slots_) {
    if (slot.instance == htim->Instance) {
      const Callback callback = compare ? slot.compare : slot.callback;
      void *const context = slot.context;

      if ((callback != nullptr) && (context != nullptr)) {
        callback(context);
      }
      return;
    }
  }
}

extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  TimUpdateRouter::Dispatch(htim);
}

extern "C" void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim) {
  if (htim && (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3 ||
               htim->Channel == HAL_TIM_ACTIVE_CHANNEL_4))
    TimUpdateRouter::Dispatch(htim, true);
}
