/**
 * @file GpioInterface.hpp
 * @author Keten (2863861004@qq.com)
 * @brief 为hal库gpio操作封装bsp
 * @version 0.1
 * @date 2026-08-05
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note : 推荐实例化命名要准确表达出output或者input，如gpioa_o_1, gpiob_i_2
 * @versioninfo :
 */
#pragma once
#include "BspStatus.hpp"
#include "stm32f1xx.h"
#include <atomic>
#include <cstdint>

// CubeMX configures the pin. App assigns a unique pin to each object.
class GpioInterface final {
public:
  enum class Mode { Input, Output };
  struct Config {
    GPIO_TypeDef *port;
    std::uint16_t mask;
    Mode mode;
  };
  using Callback = void (*)();
  explicit constexpr GpioInterface(Config config) noexcept : config_(config) {}
  GpioInterface(const GpioInterface &) = delete;
  GpioInterface &operator=(const GpioInterface &) = delete;
  ~GpioInterface() { DeInit(); }

  [[nodiscard]] BspStatus Init() noexcept;
  void DeInit() noexcept;
  [[nodiscard]] bool IsOutput() const noexcept {
    return initialized_ && config_.mode == Mode::Output;
  }
  [[nodiscard]] BspStatus Write(bool high) noexcept;
  [[nodiscard]] BspStatus Read(bool &high) const noexcept;
  [[nodiscard]] BspStatus RegisterExti(Callback callback) noexcept;
  void UnregisterExti() noexcept;
  void OnInterrupt() noexcept;

private:
  const Config config_;
  bool initialized_{false};
  static_assert(std::atomic<Callback>::is_always_lock_free);
  std::atomic<Callback> callback_{nullptr};
};
