/**
 * @file TB6612.hpp
 * @author Keten (2863861004@qq.com)
 * @brief tb6612直流有刷电机pwm调速模块
 * @version 0.1
 * @date 2026-08-05
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#pragma once
#include "GpioInterface.hpp"
#include "PWMInterface.hpp"

// One TB6612 bridge. Board owns STBY and starts PWM at zero duty.
// Keep STBY low during bring-up. Zero demand is not a power disconnect.
class TB6612 final {
public:
  TB6612(PWMInterface &pwm, PWMInterface::Channel channel,
         GpioInterface &in1, GpioInterface &in2) noexcept
      : pwm_(pwm), channel_(channel), in1_(in1), in2_(in2) {}
  ~TB6612() {
    if (ready_) {
      if (IsReady())
        (void)SetDrive(0);
      pwm_.UnbindChannel(channel_, this);
    }
  }
  TB6612(const TB6612 &) = delete;
  TB6612 &operator=(const TB6612 &) = delete;
  [[nodiscard]] BspStatus Init() noexcept;
  [[nodiscard]] bool IsReady() const noexcept {
    return ready_ && pwm_.IsRunning(channel_) && in1_.IsOutput() &&
           in2_.IsOutput();
  }
  // [-1000,1000]. Positive means IN1 high, IN2 low. Command zero before
  // reversal and allow the PWM preload to latch before driving again.
  [[nodiscard]] BspStatus SetDrive(std::int16_t permille) noexcept;

private:
  PWMInterface &pwm_;
  const PWMInterface::Channel channel_;
  GpioInterface &in1_;
  GpioInterface &in2_;
  bool ready_{false};
  int direction_{0};
};
