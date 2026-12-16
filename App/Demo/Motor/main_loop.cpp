#include "main_loop.h"
#include "BoardConfig.hpp"
#include "EncoderInterface.hpp"
#include "TB6612.hpp"

namespace {
PWMInterface motor_pwm{Board::motor_pwm};
GpioInterface right_in1{Board::right_in1};
GpioInterface right_in2{Board::right_in2};
TB6612 right_driver{motor_pwm, Board::right_pwm, right_in1, right_in2};
EncoderInterface right_encoder{&Board::right_encoder};
std::uint32_t last_ms{};
} // namespace

volatile std::int64_t count_right{};
volatile BspStatus app_init_status{BspStatus::NotInitialized};

extern "C" void appInit(void) {
  // 隔离动力电源后验证零占空和反馈。零命令不代表电机已断电。
  auto check = [](BspStatus status) {
    app_init_status = status;
    return IsOk(status);
  };
  if (!check(right_in1.Init()) || !check(right_in2.Init()) ||
      !check(right_encoder.Init()) || !check(right_encoder.Start()) ||
      !check(motor_pwm.Init()) || !check(motor_pwm.Start(Board::right_pwm)) ||
      !check(right_driver.Init()))
    return;
  app_init_status = right_driver.SetDrive(0);
}

extern "C" void appLoop(void) {
  const auto now = HAL_GetTick();
  if (!IsOk(app_init_status) || now - last_ms < Board::period_ms)
    return;
  last_ms = now;
  count_right = WheelFeedback::ForwardCount(
      right_encoder.GetCount(), Board::reverse_right_encoder);
}
