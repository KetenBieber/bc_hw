#pragma once

#include "BspStatus.hpp"
#include "DmaChannel.hpp"
#include "RingQueue.hpp"
#include <cstddef>
#include <cstdint>

// App 独占传入的 USART 和 DMA。单一前台，相关 IRQ 同抢占级。
class UartPort final {
public:
  static constexpr std::size_t kPacketPayloadSize = 32;
  struct Packet {
    std::uint16_t len{};
    std::uint8_t data[kPacketPayloadSize]{};
  };
  struct Diagnostics {
    std::uint32_t dropped_bytes{};
    std::uint32_t errors{};
    std::uint32_t last_uart_error{}; // SR 的 PE/FE/NE/ORE 位，DMA 错误为 0
    BspStatus last_error{BspStatus::Ok};
    bool recovery_pending{};
    bool tx_busy{};
  };

  struct Config {
    USART_TypeDef *uart;
    DmaChannel rx{}, tx{};
  };
  // RX 数据和队列槽、TX 两个等长槽均由 App 提供，寿命覆盖串口。
  struct RxBuffer {
    template <std::size_t N>
    explicit RxBuffer(Packet (&slots)[N]) noexcept : queue(slots) {}

  private:
    friend class UartPort;
    std::uint8_t dma[2 * kPacketPayloadSize]{};
    RingQueue<Packet> queue;
  };

  explicit UartPort(Config config, RxBuffer *rx = nullptr) noexcept
      : config_(config), rx_(rx) {}
  template <std::size_t N>
  UartPort(Config config, RxBuffer *rx, std::uint8_t (&tx)[2][N]) noexcept
      : config_(config), rx_(rx), tx_{tx[0], tx[1]}, tx_capacity_(N) {
    static_assert(N <= UINT16_MAX);
  }
  ~UartPort();
  UartPort(const UartPort &) = delete;
  UartPort &operator=(const UartPort &) = delete;

  // 对应 MX 初始化后检查 8 位无校验串口。仅使用 DMA 的方向需要通道。
  // 正常重复调用无副作用。RX 使用循环字节 DMA，TX 使用普通字节 DMA。
  [[nodiscard]] BspStatus Init() noexcept;
  [[nodiscard]] BspStatus StartRxDmaIdle() noexcept;
  // 每次最多恢复一次。故障时中止双向传输，丢弃待发和未读数据，失败可重试。
  [[nodiscard]] BspStatus Service() noexcept;
  // 仅交付字节块，不保证协议帧边界。无可读数据或故障时返回 false，输出不变。
  [[nodiscard]] bool Read(Packet &packet) noexcept;
  // Init 后可用。复制 1..单槽容量 字节，一笔在发、一笔待发，满则 Busy。
  [[nodiscard]] BspStatus WriteDma(const std::uint8_t *data,
                                   std::size_t len) noexcept;
  // 仅限允许阻塞且 SysTick 正常的前台。1..65535 字节，禁止 UINT32_MAX。
  [[nodiscard]] BspStatus Write(const std::uint8_t *data, std::size_t len,
                                std::uint32_t timeout_ms) noexcept;
  [[nodiscard]] Diagnostics GetDiagnostics() const noexcept;

  // 只由 App 的对应 USART、RX DMA、TX DMA IRQ 转发。
  void OnInterrupt() noexcept;
  void OnRxDmaInterrupt() noexcept;
  void OnTxDmaInterrupt() noexcept;

private:
  void StopTransfers() noexcept;
  BspStatus StartReceive() noexcept;
  void Receive() noexcept;
  void Enqueue(const std::uint8_t *data, std::size_t len) noexcept;
  void Transmit() noexcept;
  void Fault(std::uint32_t error) noexcept;

  const Config config_;
  bool initialized_{};
  Diagnostics diagnostics_{};
  bool rx_requested_{};
  RxBuffer *const rx_;
  std::size_t position_{};
  std::uint8_t *tx_[2]{};
  std::size_t tx_capacity_{};
  std::uint16_t lengths_[2]{};
  unsigned active_{};
};
