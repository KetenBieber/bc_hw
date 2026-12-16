#pragma once
#include "BoardConfig.hpp"
#include "DWTInterface.hpp"
#include "EncoderInterface.hpp"
#include "MPU6050.hpp"
#include "TB6612.hpp"
#include "GpioInterface.hpp"
#include "PWMInterface.hpp"

namespace Hardware {
extern DWTInterface dwt;
extern HardwareI2C bus;
extern MPU6050<HardwareI2C> imu;
extern EncoderInterface left_encoder, right_encoder;
extern PWMInterface motor_pwm;
extern GpioInterface left_in1, left_in2, right_in1, right_in2;
extern TB6612 left_driver, right_driver;
} // namespace Hardware
