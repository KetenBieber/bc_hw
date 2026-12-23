#pragma once
#include "EncoderInterface.hpp"

// 单前台更新，电机只读。source 在初次采样后绑定，用于保留停表禁驱动检查。
struct MotorState {
  const EncoderInterface *source{};
  std::int64_t count{};
  float turns{}, rpm{};

  bool Ready() const noexcept { return source && source->IsRunning(); }
};
