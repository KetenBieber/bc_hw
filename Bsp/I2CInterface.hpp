/**
 * @file I2CInterface.hpp
 * @author Keten (2863861004@qq.com)
 * @brief
 * @version 0.1
 * @date 2026-08-06
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */

#pragma once

#include "stm32f1xx_hal.h"

#include <cstdint>

class I2CInterface {};

/**
 * @brief GPIO open-drain software I2C master.
 *
 * CubeMX must configure both pins as open-drain outputs and release them high.
 * Timing is injected so this class does not initialize or reset the system DWT.
 * The object is not reentrant; one transaction must finish before another one
 * starts on the same instance.
 */
class SoftI2CInterface final {
public:
  using DelayMicrosecondsFunction =
      void (*)(std::uint32_t microseconds) noexcept;
  using GetTimeMicrosecondsFunction = std::uint64_t (*)() noexcept;

  explicit SoftI2CInterface(
      GPIO_TypeDef *scl_group, std::uint32_t scl_pin, GPIO_TypeDef *sda_group,
      std::uint32_t sda_pin, DelayMicrosecondsFunction delay_microseconds,
      GetTimeMicrosecondsFunction get_time_microseconds) noexcept
      : scl_group_(scl_group), sda_group_(sda_group), scl_pin_(scl_pin),
        sda_pin_(sda_pin), delay_microseconds_(delay_microseconds),
        get_time_microseconds_(get_time_microseconds) {}

  SoftI2CInterface(const SoftI2CInterface &) = delete;
  SoftI2CInterface &operator=(const SoftI2CInterface &) = delete;
  SoftI2CInterface(SoftI2CInterface &&) = delete;
  SoftI2CInterface &operator=(SoftI2CInterface &&) = delete;

  /** Releases both lines and attempts to recover a stuck bus. */
  [[nodiscard]] bool Init() noexcept;

  [[nodiscard]] bool IsInitialized() const noexcept { return initialized_; }

  /** Writes a one-byte register address followed by length data bytes. */
  [[nodiscard]] bool i2cMemWrite(std::uint8_t address_7bit, std::uint8_t reg,
                                 const std::uint8_t *data,
                                 std::uint16_t length) noexcept;

  /** Writes a register address, issues repeated START, then reads data. */
  [[nodiscard]] bool i2cMemRead(std::uint8_t address_7bit, std::uint8_t reg,
                                std::uint8_t *data,
                                std::uint16_t length) noexcept;

private:
  static constexpr std::uint64_t kI2cTimeoutUs{50ULL};
  static constexpr std::uint32_t kI2cHalfPeriodUs{2U};

  [[nodiscard]] static bool IsSingleGpioPin(std::uint32_t pin) noexcept;

  void scl_low() noexcept;
  void scl_release() noexcept;
  void sda_low() noexcept;
  void sda_release() noexcept;

  [[nodiscard]] bool scl_read() const noexcept;
  [[nodiscard]] bool sda_read() const noexcept;

  [[nodiscard]] bool scl_release_and_wait() noexcept;
  [[nodiscard]] bool i2c_start() noexcept;
  void i2c_stop() noexcept;
  [[nodiscard]] bool i2c_write_byte(std::uint8_t byte) noexcept;
  [[nodiscard]] bool i2c_read_byte(std::uint8_t *byte, bool send_ack) noexcept;
  [[nodiscard]] bool i2c_recover_bus() noexcept;

  GPIO_TypeDef *scl_group_{nullptr};
  GPIO_TypeDef *sda_group_{nullptr};
  std::uint32_t scl_pin_{0U};
  std::uint32_t sda_pin_{0U};

  DelayMicrosecondsFunction delay_microseconds_{nullptr};
  GetTimeMicrosecondsFunction get_time_microseconds_{nullptr};
  bool initialized_{false};
};
