/**
 * @file I2CInterface.cpp
 * @author Keten (2863861004@qq.com)
 * @brief HAL库I2C cpp接口
 * @version 0.1
 * @date 2026-08-06
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */

#include "I2CInterface.hpp"

bool SoftI2CInterface::IsSingleGpioPin(std::uint32_t pin) noexcept {
  return (pin != 0U) && ((pin & (pin - 1U)) == 0U) &&
         ((pin & ~static_cast<std::uint32_t>(GPIO_PIN_All)) == 0U);
}

bool SoftI2CInterface::Init() noexcept {
  initialized_ = false;

  if ((scl_group_ == nullptr) || (sda_group_ == nullptr) ||
      !IsSingleGpioPin(scl_pin_) || !IsSingleGpioPin(sda_pin_) ||
      ((scl_group_ == sda_group_) && (scl_pin_ == sda_pin_)) ||
      (delay_microseconds_ == nullptr) || (get_time_microseconds_ == nullptr)) {
    return false;
  }

  sda_release();
  scl_release();
  delay_microseconds_(10U);

  initialized_ = i2c_recover_bus();
  return initialized_;
}

void SoftI2CInterface::scl_low() noexcept {
  scl_group_->BSRR = scl_pin_ << 16U;
}

void SoftI2CInterface::scl_release() noexcept { scl_group_->BSRR = scl_pin_; }

void SoftI2CInterface::sda_low() noexcept {
  sda_group_->BSRR = sda_pin_ << 16U;
}

void SoftI2CInterface::sda_release() noexcept { sda_group_->BSRR = sda_pin_; }

bool SoftI2CInterface::scl_read() const noexcept {
  return (scl_group_->IDR & scl_pin_) != 0U;
}

bool SoftI2CInterface::sda_read() const noexcept {
  return (sda_group_->IDR & sda_pin_) != 0U;
}

bool SoftI2CInterface::scl_release_and_wait() noexcept {
  const std::uint64_t start_us = get_time_microseconds_();

  scl_release();

  while (!scl_read()) {
    if ((get_time_microseconds_() - start_us) >= kI2cTimeoutUs) {
      return false;
    }
  }

  return true;
}

bool SoftI2CInterface::i2c_start() noexcept {
  // SDA transitions high-to-low while SCL is high to generate START.
  sda_release();
  delay_microseconds_(kI2cHalfPeriodUs);

  if (!scl_release_and_wait()) {
    return false;
  }

  delay_microseconds_(kI2cHalfPeriodUs);

  // SDA low before START means another device or a stuck slave owns the bus.
  if (!sda_read()) {
    scl_low();
    return false;
  }

  sda_low();
  delay_microseconds_(kI2cHalfPeriodUs);

  scl_low();
  delay_microseconds_(kI2cHalfPeriodUs);
  return true;
}

void SoftI2CInterface::i2c_stop() noexcept {
  // SDA transitions low-to-high while SCL is high to generate STOP.
  scl_low();
  sda_low();
  delay_microseconds_(kI2cHalfPeriodUs);

  (void)scl_release_and_wait();
  delay_microseconds_(kI2cHalfPeriodUs);

  sda_release();
  delay_microseconds_(kI2cHalfPeriodUs);
}

bool SoftI2CInterface::i2c_write_byte(std::uint8_t byte) noexcept {
  for (std::uint8_t mask = 0x80U; mask != 0U; mask >>= 1U) {
    scl_low();

    if ((byte & mask) != 0U) {
      sda_release();
    } else {
      sda_low();
    }

    delay_microseconds_(kI2cHalfPeriodUs);

    if (!scl_release_and_wait()) {
      return false;
    }

    delay_microseconds_(kI2cHalfPeriodUs);
    scl_low();
  }

  // Ninth clock: release SDA and let the receiver drive ACK low.
  sda_release();
  delay_microseconds_(kI2cHalfPeriodUs);

  if (!scl_release_and_wait()) {
    return false;
  }

  delay_microseconds_(kI2cHalfPeriodUs);
  const bool ack_received = !sda_read();

  scl_low();
  delay_microseconds_(kI2cHalfPeriodUs);
  return ack_received;
}

bool SoftI2CInterface::i2c_read_byte(std::uint8_t *byte,
                                     bool send_ack) noexcept {
  if (byte == nullptr) {
    return false;
  }

  std::uint8_t value = 0U;
  sda_release();

  for (std::uint8_t i = 0U; i < 8U; ++i) {
    scl_low();
    delay_microseconds_(kI2cHalfPeriodUs);

    if (!scl_release_and_wait()) {
      return false;
    }

    delay_microseconds_(kI2cHalfPeriodUs);

    value <<= 1U;
    if (sda_read()) {
      value |= 1U;
    }
  }

  // ACK requests another byte; NACK terminates the final received byte.
  scl_low();
  if (send_ack) {
    sda_low();
  } else {
    sda_release();
  }

  delay_microseconds_(kI2cHalfPeriodUs);

  if (!scl_release_and_wait()) {
    sda_release();
    return false;
  }

  delay_microseconds_(kI2cHalfPeriodUs);
  scl_low();
  sda_release();

  *byte = value;
  return true;
}

bool SoftI2CInterface::i2c_recover_bus() noexcept {
  sda_release();
  scl_release();
  delay_microseconds_(5U);

  if (scl_read() && sda_read()) {
    return true;
  }

  // A slave stuck mid-byte may release SDA after at most nine SCL pulses.
  sda_release();

  for (std::uint8_t i = 0U; i < 9U; ++i) {
    scl_low();
    delay_microseconds_(kI2cHalfPeriodUs);

    if (!scl_release_and_wait()) {
      return false;
    }

    delay_microseconds_(kI2cHalfPeriodUs);

    if (sda_read()) {
      break;
    }
  }

  i2c_stop();
  return scl_read() && sda_read();
}

bool SoftI2CInterface::i2cMemWrite(std::uint8_t address_7bit, std::uint8_t reg,
                                   const std::uint8_t *data,
                                   std::uint16_t length) noexcept {
  if (!initialized_ || (address_7bit > 0x7FU) ||
      ((data == nullptr) && (length != 0U))) {
    return false;
  }

  if (!i2c_start()) {
    return false;
  }

  if (!i2c_write_byte(static_cast<std::uint8_t>(address_7bit << 1U)) ||
      !i2c_write_byte(reg)) {
    i2c_stop();
    return false;
  }

  for (std::uint16_t i = 0U; i < length; ++i) {
    if (!i2c_write_byte(data[i])) {
      i2c_stop();
      return false;
    }
  }

  i2c_stop();
  return true;
}

bool SoftI2CInterface::i2cMemRead(std::uint8_t address_7bit, std::uint8_t reg,
                                  std::uint8_t *data,
                                  std::uint16_t length) noexcept {
  if (!initialized_ || (address_7bit > 0x7FU) || (data == nullptr) ||
      (length == 0U)) {
    return false;
  }

  if (!i2c_start()) {
    return false;
  }

  if (!i2c_write_byte(static_cast<std::uint8_t>(address_7bit << 1U)) ||
      !i2c_write_byte(reg) || !i2c_start() ||
      !i2c_write_byte(static_cast<std::uint8_t>((address_7bit << 1U) | 1U))) {
    i2c_stop();
    return false;
  }

  for (std::uint16_t i = 0U; i < length; ++i) {
    const bool send_ack = (i + 1U) < length;

    if (!i2c_read_byte(&data[i], send_ack)) {
      i2c_stop();
      return false;
    }
  }

  i2c_stop();
  return true;
}
