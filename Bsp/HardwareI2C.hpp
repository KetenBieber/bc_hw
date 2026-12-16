#pragma once

#include "BspStatus.hpp"
#include "stm32f1xx_hal.h"
#include <cstdint>

// 前台独占 I2C1，调用期间须保持 HAL 毫秒时基运行。App 串行安排所有访问。
// CubeMX 负责初始化引脚、重映射和外设，本对象只借用句柄。
class HardwareI2C final {
public:
  explicit HardwareI2C(I2C_HandleTypeDef &handle) noexcept : handle_(handle) {}
  ~HardwareI2C();
  HardwareI2C(const HardwareI2C &) = delete;
  HardwareI2C &operator=(const HardwareI2C &) = delete;

  // MX_I2C1_Init 后调用。成功后重复调用无副作用，失败不占用总线，可重试。
  [[nodiscard]] BspStatus Init() noexcept;
  [[nodiscard]] bool IsInitialized() const noexcept { return owner_ == this; }

  // 未左移的 7 位地址，8 位寄存器地址，length 为非零字节数。
  // 传输前等待 BUSY 释放，最多检查 4096 次或经过 2 个 HAL tick，仍忙返回 Busy。
  // 同步传输的 HAL 超时参数另为 4 ms。失败时丢弃读缓冲区，写入可能部分完成。
  [[nodiscard]] BspStatus ReadRegister(std::uint8_t address, std::uint8_t reg,
                                       std::uint8_t *data,
                                       std::uint16_t length) noexcept;
  [[nodiscard]] BspStatus WriteRegister(std::uint8_t address, std::uint8_t reg,
                                        const std::uint8_t *data,
                                        std::uint16_t length) noexcept;

  // 前台调用，地址和长度同同步接口。Ok 仅表示启动，前缀仍由 HAL 轮询。
  // DMA 可访问缓冲区在 TakeResult 返回 true 前归总线独占，期间禁止销毁对象。
  // 调用方持续轮询，timeout_ms 非零，从启动前计时，已发布的完成优先交付。
  [[nodiscard]] BspStatus BeginReadRegister(std::uint8_t address, std::uint8_t reg,
      std::uint8_t *data, std::uint16_t length, std::uint32_t timeout_ms) noexcept;
  [[nodiscard]] BspStatus BeginWriteRegister(std::uint8_t address, std::uint8_t reg,
      const std::uint8_t *data, std::uint16_t length, std::uint32_t timeout_ms) noexcept;
  // 空闲或尚未完成返回 false，不改 result。仅 Ok 可使用接收数据。
  [[nodiscard]] bool TakeResult(BspStatus &result) noexcept;

  enum class Event { Rx, Tx, Error };
  static void OnInterrupt(I2C_HandleTypeDef *handle, Event event) noexcept;

private:
  enum class State { Idle, Reading, Writing, Done, Recovering, Fault };
  BspStatus Begin(Event direction, std::uint8_t address, std::uint8_t reg,
                  std::uint8_t *data, std::uint16_t length, std::uint32_t timeout_ms) noexcept;
  bool DmaLinked() const noexcept;
  BspStatus Recover(BspStatus reason) noexcept;
  State state_{State::Idle};
  BspStatus result_{BspStatus::Ok};
  std::uint32_t started_ms_{}, timeout_ms_{}, hal_error_{};
  [[nodiscard]] BspStatus Check(std::uint8_t address, const void *data,
                                std::uint16_t length) const noexcept;
  I2C_HandleTypeDef &handle_;
  inline static HardwareI2C *owner_{nullptr};
};
