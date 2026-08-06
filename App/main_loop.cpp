/**
 * @file main_loop.cpp
 * @author Keten (2863861004@qq.com)
 * @brief 主任务
 * @version 0.1
 * @date 2026-08-06
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#include "main_loop.h"
#include "BspStatus.hpp"
#include "DWTInterface.hpp"
#include "EncoderInterface.hpp"
#include "I2CInterface.hpp"
#include "TimerInterface.hpp"
#include "main.h"
#include "stm32f103xb.h"
#include "stm32f1xx_hal_gpio.h"
#include "tim.h"
#include <cstddef>

DWTInterface dwt{};
SoftI2CInterface soft_i2c{
    GPIOB,
    GPIO_PIN_8,
    GPIOB,
    GPIO_PIN_9,
    [](std::uint32_t us) noexcept { dwt.DelayMicroseconds(us); },

    []() noexcept -> std::uint64_t { return dwt.GetTimelineMicroseconds(); }};

EncoderInstance left_encoder{&htim2};
EncoderInstance right_encoder{&htim4};

void ControlTick(void *context) noexcept { (void)context; }

TimerInterface control_timer{&htim3, ControlTick, nullptr};

extern "C" void appInit(void) {
  // 初始化dwt
  if (!dwt.Init(72000000U)) {
    Error_Handler();
  }

  // 初始化I2C
  if (!soft_i2c.Init()) {
    Error_Handler();
  }

  if (!IsOk(left_encoder.Init())) {
    Error_Handler();
  }
  if (!IsOk(right_encoder.Init())) {
    Error_Handler();
  }

  left_encoder.Start();
  right_encoder.Start();
}

std::int64_t count_left = 0;
std::int64_t count_right = 0;

extern "C" void appLoop(void) {

  count_left = left_encoder.GetCount();
  count_right = right_encoder.GetCount();
  // 延迟10ms
  dwt.DelayMilliseconds(10);
}
