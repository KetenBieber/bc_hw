#include "main_loop.h"
#include "BoardConfig.hpp"
#include "EncoderInterface.hpp"

namespace {
EncoderInterface left{&Board::left_encoder};
EncoderInterface right{&Board::right_encoder};
std::uint32_t last_ms{};
} // namespace

WheelFeedback left_wheel{}, right_wheel{};
volatile std::int64_t count_left{}, count_right{};
BspStatus app_init_status{BspStatus::NotInitialized};

extern "C" void appInit(void) {
  app_init_status = left.Init();
  if (IsOk(app_init_status))
    app_init_status = right.Init();
  if (IsOk(app_init_status))
    app_init_status = left.Start();
  if (IsOk(app_init_status))
    app_init_status = right.Start();
}

extern "C" void appLoop(void) {
  const auto now = HAL_GetTick();
  if (!IsOk(app_init_status) || now - last_ms < Board::period_ms)
    return;
  last_ms = now;
  left_wheel.Update(left.GetAbsoluteCount(), now, Board::left_feedback);
  right_wheel.Update(right.GetAbsoluteCount(), now, Board::right_feedback);
  count_left = left_wheel.forward_count;
  count_right = right_wheel.forward_count;
}
