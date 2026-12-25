#pragma once

#include "DmaChannel.hpp"
#include "SoftwareI2C.hpp"
#include <atomic>

// 单主机，单前台。EV、ER 和两路 DMA 使用相同抢占级。MX 负责外设和引脚配置。
class HardwareI2C final {
public:
  struct Pin {
    GPIO_TypeDef *port{};
    std::uint16_t mask{}; // 单个 GPIO_PIN_x
  };
  struct Config {
    I2C_TypeDef *i2c;
    DmaChannel rx, tx;
    Pin scl{}, sda{}; // 提供清线时钟时，必须传入实际的复用开漏引脚
  };
  explicit HardwareI2C(
      Config config, SoftwareI2C::DelayMicrosecondsFunction delay = nullptr,
      SoftwareI2C::GetTimeMicrosecondsFunction now = nullptr) noexcept
      : config_(config), delay_(delay), now_(now) {}
  ~HardwareI2C();
  HardwareI2C(const HardwareI2C &) = delete;
  HardwareI2C &operator=(const HardwareI2C &) = delete;

  // MX_DMA_Init 和对应 MX_I2Cx_Init 后调用，重复成功不改变传输。
  [[nodiscard]] BspStatus Init() noexcept;
  [[nodiscard]] bool IsInitialized() const noexcept { return initialized_; }

  // 7 位未左移地址，8 位寄存器，1..65535 字节。同步调用依赖 IRQ 和毫秒 tick，
  // 等待总线空闲另计，传输限时 4 ms。失败时丢弃读缓冲，写入可能部分完成。
  [[nodiscard]] BspStatus ReadRegister(std::uint8_t address, std::uint8_t reg,
                                       std::uint8_t *data,
                                       std::uint16_t length) noexcept;
  [[nodiscard]] BspStatus WriteRegister(std::uint8_t address, std::uint8_t reg,
                                        const std::uint8_t *data,
                                        std::uint16_t length) noexcept;

  // timeout_ms 非零。Ok 表示已请求 START，含地址 NACK 在内的结果由前台
  // TakeResult 交付。交付前保持对象和缓冲有效，不得修改或再次提交。
  [[nodiscard]] BspStatus
  BeginReadRegister(std::uint8_t address, std::uint8_t reg, std::uint8_t *data,
                    std::uint16_t length, std::uint32_t timeout_ms) noexcept;
  [[nodiscard]] BspStatus BeginWriteRegister(std::uint8_t address,
                                             std::uint8_t reg,
                                             const std::uint8_t *data,
                                             std::uint16_t length,
                                             std::uint32_t timeout_ms) noexcept;
  // 空闲或未完成返回 false，保持输出。仅 Ok 时读数据有效。
  [[nodiscard]] bool TakeResult(BspStatus &result) noexcept;

  // 仅供 App 从对应 IRQ 转发。无等待，不在中断中清线。
  void OnEventInterrupt() noexcept;
  void OnErrorInterrupt() noexcept;
  void OnRxDmaInterrupt() noexcept;
  void OnTxDmaInterrupt() noexcept;

private:
  enum class State : std::uint32_t {
    Idle,
    Address,
    Register,
    Restart,
    Single,
    Rx,
    Tx,
    Drain,
    Done
  };
  BspStatus Begin(std::uint8_t address, std::uint8_t reg, std::uint8_t *rx,
                  const std::uint8_t *tx, std::uint16_t length,
                  std::uint32_t timeout_ms) noexcept;
  BspStatus Wait(BspStatus start) noexcept;
  BspStatus EnsureBusIdle() noexcept;
  void ResetPeripheral() noexcept;
  void StopRequests() noexcept;
  void Finish(BspStatus status) noexcept;

  const Config config_;
  SoftwareI2C::DelayMicrosecondsFunction delay_;
  SoftwareI2C::GetTimeMicrosecondsFunction now_;
  bool initialized_{};
  static_assert(std::atomic<State>::is_always_lock_free);
  std::atomic<State> state_{State::Idle};
  std::uint8_t *rx_{};
  const std::uint8_t *tx_{};
  std::uint16_t length_{};
  std::uint8_t address_{}, reg_{};
  BspStatus result_{};
  std::uint32_t started_ms_{}, timeout_ms_{};
  volatile std::uint32_t clear_attempts_{}, clear_successes_{};
  volatile BspStatus last_clear_{BspStatus::NotInitialized};
};
