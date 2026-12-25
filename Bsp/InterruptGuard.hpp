#pragma once
#include "stm32f1xx.h"
#include <cstdint>

// 只保护短时状态交接。支持嵌套，退出恢复原来的 PRIMASK。
class InterruptGuard final {
public:
  InterruptGuard() noexcept : saved_(__get_PRIMASK()) { __disable_irq(); }
  ~InterruptGuard() { __set_PRIMASK(saved_); }
  InterruptGuard(const InterruptGuard &) = delete;
  InterruptGuard &operator=(const InterruptGuard &) = delete;

private:
  const std::uint32_t saved_;
};
