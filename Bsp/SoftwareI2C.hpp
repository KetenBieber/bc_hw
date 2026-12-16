/**
 * @file SoftwareI2C.hpp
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

#include "GpioInterface.hpp"

/**
 * @brief GPIO open-drain software I2C master.
 *
 * CubeMX must configure both pins as open-drain outputs and release them high.
 * Timing is injected so this class does not initialize or reset the system DWT.
 * The object is not reentrant; one transaction must finish before another one
 * starts on the same instance.
 */
// Blocking, single-owner bus. Serialize all transactions in the main loop.
// Never access the same bus from an ISR or a time-critical control callback.
class SoftwareI2C final {
public:
  using DelayMicrosecondsFunction =
      void (*)(std::uint32_t microseconds) noexcept;
  using GetTimeMicrosecondsFunction = std::uint64_t (*)() noexcept;

  explicit SoftwareI2C(
      GPIO_TypeDef *scl_port, std::uint16_t scl_pin, GPIO_TypeDef *sda_port,
      std::uint16_t sda_pin, DelayMicrosecondsFunction delay_microseconds,
      GetTimeMicrosecondsFunction get_time_microseconds) noexcept
      : scl_({scl_port, scl_pin, GpioInterface::Mode::Output}),
        sda_({sda_port, sda_pin, GpioInterface::Mode::Output}),
        delay_microseconds_(delay_microseconds),
        get_time_microseconds_(get_time_microseconds) {}

  SoftwareI2C(const SoftwareI2C &) = delete;
  SoftwareI2C &operator=(const SoftwareI2C &) = delete;
  SoftwareI2C(SoftwareI2C &&) = delete;
  SoftwareI2C &operator=(SoftwareI2C &&) = delete;

  /** Releases both lines and attempts to recover a stuck bus. */
  [[nodiscard]] BspStatus Init() noexcept;

  [[nodiscard]] bool IsInitialized() const noexcept { return initialized_; }

  /** Writes a one-byte register address followed by length data bytes. */
  [[nodiscard]] BspStatus WriteRegister(std::uint8_t address_7bit,
                                        std::uint8_t reg,
                                        const std::uint8_t *data,
                                        std::uint16_t length) noexcept;

  /** Repeated START read. Discard the entire buffer on any error. */
  [[nodiscard]] BspStatus ReadRegister(std::uint8_t address_7bit,
                                       std::uint8_t reg, std::uint8_t *data,
                                       std::uint16_t length) noexcept;

private:
  static constexpr std::uint64_t kI2CTimeoutUs{50ULL};
  static constexpr std::uint32_t kI2CHalfPeriodUs{2U};

  void DriveSclLow() noexcept;
  void ReleaseScl() noexcept;
  void DriveSdaLow() noexcept;
  void ReleaseSda() noexcept;

  [[nodiscard]] bool ReadScl() const noexcept;
  [[nodiscard]] bool ReadSda() const noexcept;

  [[nodiscard]] bool ReleaseSclAndWait() noexcept;
  [[nodiscard]] BspStatus SendStart() noexcept;
  BspStatus SendStop() noexcept;
  [[nodiscard]] BspStatus WriteByte(std::uint8_t byte) noexcept;
  [[nodiscard]] BspStatus ReadByte(std::uint8_t *byte,
                                        bool send_ack) noexcept;
  [[nodiscard]] BspStatus RecoverBus() noexcept;

  GpioInterface scl_, sda_;

  DelayMicrosecondsFunction delay_microseconds_{nullptr};
  GetTimeMicrosecondsFunction get_time_microseconds_{nullptr};
  bool initialized_{false};
};
