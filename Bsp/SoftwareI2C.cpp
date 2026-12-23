/**
 * @file SoftwareI2C.cpp
 * @author Keten (2863861004@qq.com)
 * @brief GPIO 开漏模拟 I2C 主机
 * @version 0.1
 * @date 2026-08-06
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */

#include "SoftwareI2C.hpp"

BspStatus SoftwareI2C::Init() noexcept {
  if (initialized_)
    return BspStatus::Ok;
  if (!delay_microseconds_ || !get_time_microseconds_)
    return BspStatus::InvalidArgument;
  auto status = scl_.Init();
  if (!IsOk(status))
    return status;
  status = sda_.Init();
  if (IsOk(status)) {
    ReleaseSda();
    ReleaseScl();
    delay_microseconds_(10U);
    status = RecoverBus();
  }
  if (!IsOk(status)) {
    sda_.DeInit();
    scl_.DeInit();
    return status;
  }
  initialized_ = true;
  return BspStatus::Ok;
}

// Private lines remain exclusively initialized throughout each transaction.
void SoftwareI2C::DriveSclLow() noexcept { (void)scl_.Write(false); }
void SoftwareI2C::ReleaseScl() noexcept { (void)scl_.Write(true); }
void SoftwareI2C::DriveSdaLow() noexcept { (void)sda_.Write(false); }
void SoftwareI2C::ReleaseSda() noexcept { (void)sda_.Write(true); }
bool SoftwareI2C::ReadScl() const noexcept {
  bool level = false;
  return IsOk(scl_.Read(level)) && level;
}
bool SoftwareI2C::ReadSda() const noexcept {
  bool level = false;
  return IsOk(sda_.Read(level)) && level;
}

bool SoftwareI2C::ReleaseSclAndWait() noexcept {
  const std::uint64_t start_us = get_time_microseconds_();

  ReleaseScl();

  // Bound polling even if the supplied clock stalls.
  for (unsigned polls = 0; !ReadScl(); ++polls) {
    if (polls >= 4096U ||
        (get_time_microseconds_() - start_us) >= kI2CTimeoutUs) {
      return false;
    }
  }

  return true;
}

BspStatus SoftwareI2C::SendStart() noexcept {
  // SDA transitions high-to-low while SCL is high to generate START.
  ReleaseSda();
  delay_microseconds_(kI2CHalfPeriodUs);

  if (!ReleaseSclAndWait()) {
    return BspStatus::Timeout;
  }

  delay_microseconds_(kI2CHalfPeriodUs);

  // SDA low before START means another device or a stuck slave owns the bus.
  if (!ReadSda()) {
    return BspStatus::Busy;
  }

  DriveSdaLow();
  delay_microseconds_(kI2CHalfPeriodUs);

  DriveSclLow();
  delay_microseconds_(kI2CHalfPeriodUs);
  return BspStatus::Ok;
}

BspStatus SoftwareI2C::SendStop() noexcept {
  // SDA transitions low-to-high while SCL is high to generate STOP.
  DriveSclLow();
  DriveSdaLow();
  delay_microseconds_(kI2CHalfPeriodUs);

  const bool released = ReleaseSclAndWait();
  delay_microseconds_(kI2CHalfPeriodUs);

  ReleaseSda();
  delay_microseconds_(kI2CHalfPeriodUs);
  if (!released)
    return BspStatus::Timeout;
  return ReadSda() ? BspStatus::Ok : BspStatus::Busy;
}

BspStatus SoftwareI2C::WriteByte(std::uint8_t byte) noexcept {
  for (std::uint8_t mask = 0x80U; mask != 0U; mask >>= 1U) {
    DriveSclLow();

    if ((byte & mask) != 0U) {
      ReleaseSda();
    } else {
      DriveSdaLow();
    }

    delay_microseconds_(kI2CHalfPeriodUs);

    if (!ReleaseSclAndWait()) {
      return BspStatus::Timeout;
    }

    delay_microseconds_(kI2CHalfPeriodUs);
    DriveSclLow();
  }

  // Ninth clock: release SDA and let the receiver drive ACK low.
  ReleaseSda();
  delay_microseconds_(kI2CHalfPeriodUs);

  if (!ReleaseSclAndWait()) {
    return BspStatus::Timeout;
  }

  delay_microseconds_(kI2CHalfPeriodUs);
  const bool ack_received = !ReadSda();

  DriveSclLow();
  delay_microseconds_(kI2CHalfPeriodUs);
  return ack_received ? BspStatus::Ok : BspStatus::NoAck;
}

BspStatus SoftwareI2C::ReadByte(std::uint8_t *byte,
                                          bool send_ack) noexcept {
  if (byte == nullptr) {
    return BspStatus::InvalidArgument;
  }

  std::uint8_t value = 0U;
  ReleaseSda();

  for (std::uint8_t i = 0U; i < 8U; ++i) {
    DriveSclLow();
    delay_microseconds_(kI2CHalfPeriodUs);

    if (!ReleaseSclAndWait()) {
      return BspStatus::Timeout;
    }

    delay_microseconds_(kI2CHalfPeriodUs);

    value <<= 1U;
    if (ReadSda()) {
      value |= 1U;
    }
  }

  // ACK requests another byte; NACK terminates the final received byte.
  DriveSclLow();
  if (send_ack) {
    DriveSdaLow();
  } else {
    ReleaseSda();
  }

  delay_microseconds_(kI2CHalfPeriodUs);

  if (!ReleaseSclAndWait()) {
    ReleaseSda();
    return BspStatus::Timeout;
  }

  delay_microseconds_(kI2CHalfPeriodUs);
  DriveSclLow();
  ReleaseSda();

  *byte = value;
  return BspStatus::Ok;
}

BspStatus SoftwareI2C::RecoverBus() noexcept {
  ReleaseSda();
  ReleaseScl();
  delay_microseconds_(5U);

  if (ReadScl() && ReadSda()) {
    return BspStatus::Ok;
  }

  // A high data bit is not proof of bus release. Keep SDA released
  // through the ACK slot so an interrupted slave transmitter sees NACK.

  for (std::uint8_t i = 0U; i < 9U; ++i) {
    DriveSclLow();
    delay_microseconds_(kI2CHalfPeriodUs);

    if (!ReleaseSclAndWait()) {
      return BspStatus::Timeout;
    }

    delay_microseconds_(kI2CHalfPeriodUs);
  }

  return SendStop();
}

BspStatus SoftwareI2C::WriteRegister(std::uint8_t address,
                                          std::uint8_t reg,
                                          const std::uint8_t *data,
                                          std::uint16_t length) noexcept {
  if (!initialized_)
    return BspStatus::NotInitialized;
  if (address > 0x7F || !data || !length)
    return BspStatus::InvalidArgument;
  auto status = SendStart();
  if (!IsOk(status))
    return status;
  status = WriteByte(address << 1);
  if (IsOk(status))
    status = WriteByte(reg);
  for (std::uint16_t i = 0; IsOk(status) && i < length; ++i)
    status = WriteByte(data[i]);
  const auto stop = SendStop();
  return IsOk(status) ? stop : status;
}

BspStatus SoftwareI2C::ReadRegister(std::uint8_t address, std::uint8_t reg,
                                         std::uint8_t *data,
                                         std::uint16_t length) noexcept {
  if (!initialized_)
    return BspStatus::NotInitialized;
  if (address > 0x7F || !data || !length)
    return BspStatus::InvalidArgument;
  auto status = SendStart();
  if (!IsOk(status))
    return status;
  status = WriteByte(address << 1);
  if (IsOk(status))
    status = WriteByte(reg);
  if (IsOk(status))
    status = SendStart();
  if (IsOk(status))
    status = WriteByte((address << 1) | 1U);
  for (std::uint16_t i = 0; IsOk(status) && i < length; ++i)
    status = ReadByte(&data[i], i + 1U < length);
  const auto stop = SendStop();
  return IsOk(status) ? stop : status;
}
