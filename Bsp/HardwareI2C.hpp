/**
 * @file HardwareI2C.hpp
 * @author Keten (2863861004@qq.com)
 * @brief 硬件I2C接口
 * @version 0.1
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 *
 */
#pragma once

#include "BspStatus.hpp"
#include "SoftwareI2C.hpp"
#include "stm32f1xx_hal.h"
#include <atomic>
#include <cstdint>

// 前台独占 I2C1，调用期间须保持 HAL 毫秒时基运行。App 串行安排所有访问。
// CubeMX 负责初始化引脚、重映射和外设，本对象只借用句柄。
class HardwareI2C final {
public:
  explicit HardwareI2C(I2C_HandleTypeDef &handle) noexcept : handle_(handle) {}
  // Vehicle 独占重映射 I2C1 (PB8/PB9)。提供时钟才允许在传输前或 DMA 出错后
  // 对持续 BUSY、SCL 高 SDA 低的总线执行一次清线。仅前台使用。
  HardwareI2C(I2C_HandleTypeDef &handle,
              SoftwareI2C::DelayMicrosecondsFunction delay,
              SoftwareI2C::GetTimeMicrosecondsFunction now) noexcept
      : handle_(handle), delay_(delay), now_(now) {}
  ~HardwareI2C();
  HardwareI2C(const HardwareI2C &) = delete;
  HardwareI2C &operator=(const HardwareI2C &) = delete;

  // MX_I2C1_Init 后调用。成功后重复调用无副作用，失败不占用总线，可重试。
  [[nodiscard]] BspStatus Init() noexcept;
  [[nodiscard]] bool IsInitialized() const noexcept { return owner_ == this; }

  // 未左移的 7 位地址，8 位寄存器地址，length 为非零字节数。
  // 传输前等待 BUSY 释放，最多检查 4096 次或经过 2 个 HAL
  // tick，仍忙才判断是否清线。 同步传输的 HAL 超时参数另为 4
  // ms。失败时丢弃读缓冲区，写入可能部分完成。
  [[nodiscard]] BspStatus ReadRegister(std::uint8_t address, std::uint8_t reg,
                                       std::uint8_t *data,
                                       std::uint16_t length) noexcept;
  [[nodiscard]] BspStatus WriteRegister(std::uint8_t address, std::uint8_t reg,
                                        const std::uint8_t *data,
                                        std::uint16_t length) noexcept;

  // 前台调用，地址和长度同同步接口。Ok 仅表示启动，须继续调用 TakeResult。
  // 读用 IT 发寄存器地址，重复 START 后 DMA 接收（1、2 字节用 IT）。
  // 从机 NACK 等异步错误由 TakeResult 返回。写仍由 HAL 轮询地址前缀。
  // 启动时 HAL 报忙且本次等待超时则返回 Timeout，普通忙返回 Busy。
  // DMA 可访问缓冲区在 TakeResult 返回 true 前归总线独占，期间禁止销毁对象。
  // timeout_ms 非零，从启动前计时。DMA 成功后继续轮询至 BUSY 释放，
  // 到限仍忙返回 Timeout。已释放的完成优先交付，失败时丢弃缓冲区。
  [[nodiscard]] BspStatus
  BeginReadRegister(std::uint8_t address, std::uint8_t reg, std::uint8_t *data,
                    std::uint16_t length, std::uint32_t timeout_ms) noexcept;
  [[nodiscard]] BspStatus BeginWriteRegister(std::uint8_t address,
                                             std::uint8_t reg,
                                             const std::uint8_t *data,
                                             std::uint16_t length,
                                             std::uint32_t timeout_ms) noexcept;
  // 空闲或尚未完成返回 false，不改 result。仅 Ok 可使用接收数据。
  [[nodiscard]] bool TakeResult(BspStatus &result) noexcept;

  enum class Event { Rx, Tx, Error, RegisterSent };
  static void OnInterrupt(I2C_HandleTypeDef *handle, Event event) noexcept;

private:
  enum class State : std::uint32_t {
    Idle, SendingRegister, Reading, Writing, Done, Recovering, Fault
  };
  BspStatus Begin(Event direction, std::uint8_t address, std::uint8_t reg,
                  std::uint8_t *data, std::uint16_t length,
                  std::uint32_t timeout_ms) noexcept;
  bool DmaLinked() const noexcept;
  BspStatus Recover(BspStatus reason) noexcept;
  BspStatus EnsureBusIdle() noexcept;
  BspStatus Reinitialize(bool clear_lines) noexcept;
  BspStatus ClearLines() noexcept;
  // 前台发布读参数，EV 中断换向，完成/错误回调发布结果。仅前台消费。
  static_assert(std::atomic<State>::is_always_lock_free);
  std::atomic<State> state_{State::Idle};
  std::uint8_t *read_data_{};
  std::uint16_t read_length_{}, device_address_{};
  std::uint8_t register_address_{};
  BspStatus result_{BspStatus::Ok};
  std::uint32_t started_ms_{}, timeout_ms_{}, hal_error_{};
  [[nodiscard]] BspStatus Check(std::uint8_t address, const void *data,
                                std::uint16_t length) noexcept;
  I2C_HandleTypeDef &handle_;
  SoftwareI2C::DelayMicrosecondsFunction delay_{};
  SoftwareI2C::GetTimeMicrosecondsFunction now_{};
  // SWD 记录物理清线结果，独立于后续寄存器传输状态。
  volatile std::uint32_t clear_attempts_{}, clear_successes_{};
  volatile BspStatus last_clear_{BspStatus::NotInitialized};
  inline static HardwareI2C *owner_{nullptr};
};
