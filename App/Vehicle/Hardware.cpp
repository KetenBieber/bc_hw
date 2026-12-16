#include "Hardware.hpp"

namespace Hardware {
DWTInterface dwt{};
HardwareI2C bus{Board::imu_bus};
MPU6050<HardwareI2C> imu{bus, Board::imu_address};
EncoderInterface left_encoder{&Board::left_encoder};
EncoderInterface right_encoder{&Board::right_encoder};
PWMInterface motor_pwm{Board::motor_pwm};
GpioInterface left_in1{Board::left_in1};
GpioInterface left_in2{Board::left_in2};
GpioInterface right_in1{Board::right_in1};
GpioInterface right_in2{Board::right_in2};
TB6612 left_driver{motor_pwm, Board::left_pwm, left_in1, left_in2};
TB6612 right_driver{motor_pwm, Board::right_pwm, right_in1, right_in2};
} // namespace Hardware
