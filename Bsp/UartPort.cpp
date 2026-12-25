#include "UartPort.hpp"
#include "ByteDma.hpp"
#include "InterruptGuard.hpp"
#include "SystemTick.h"
#include "stm32f1xx_ll_usart.h"
#include <cstring>

namespace {
// USART 与两路 DMA 同抢占级。前台只保护状态交接，不在关中断时轮询。

constexpr auto kErrors = USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE;
} // namespace

UartPort::~UartPort() {
  InterruptGuard guard;
  if (initialized_)
    StopTransfers();
}

void UartPort::StopTransfers() noexcept {
  auto *uart = config_.uart;
  uart->CR1 &= ~(USART_CR1_IDLEIE | USART_CR1_TCIE);
  uart->CR3 &= ~(USART_CR3_DMAR | USART_CR3_DMAT | USART_CR3_EIE);
  if (rx_)
    ByteDma::Stop(config_.rx);
  if (tx_capacity_)
    ByteDma::Stop(config_.tx);
}

BspStatus UartPort::Init() noexcept {
  InterruptGuard guard;
  if (initialized_)
    return diagnostics_.recovery_pending ? diagnostics_.last_error
                                         : BspStatus::Ok;
  auto *uart = config_.uart;
  if (!uart || !(uart->CR1 & USART_CR1_UE))
    return BspStatus::NotInitialized;
  if (uart->CR1 & (USART_CR1_M | USART_CR1_PCE))
    return BspStatus::InvalidConfiguration;
  if (bool(rx_) != bool(config_.rx.dma) || (rx_ && !config_.rx.Valid()) ||
      bool(tx_capacity_) != bool(config_.tx.dma) ||
      (tx_capacity_ && !ByteDma::Configured(config_.tx, DMA_CCR_DIR)))
    return BspStatus::InvalidConfiguration;
  if (rx_)
    rx_->queue.Clear();
  initialized_ = true;
  return BspStatus::Ok;
}

BspStatus UartPort::StartRxDmaIdle() noexcept {
  InterruptGuard guard;
  if (!initialized_)
    return BspStatus::NotInitialized;
  if (diagnostics_.recovery_pending)
    return diagnostics_.last_error;
  if (rx_requested_)
    return BspStatus::Ok;
  const auto status = StartReceive();
  rx_requested_ = IsOk(status);
  return status;
}

BspStatus UartPort::StartReceive() noexcept {
  auto *uart = config_.uart;
  if (!(uart->CR1 & USART_CR1_RE) || !rx_ ||
      !ByteDma::Configured(config_.rx, DMA_CCR_CIRC))
    return BspStatus::InvalidConfiguration;
  position_ = 0;
  LL_USART_ClearFlag_IDLE(uart); // SR 后读 DR，清除启动前的 IDLE/ORE
  ByteDma::Start(config_.rx, uart->DR, rx_->dma, sizeof rx_->dma, true);
  uart->CR3 |= USART_CR3_DMAR | USART_CR3_EIE;
  uart->CR1 |= USART_CR1_IDLEIE;
  return BspStatus::Ok;
}

void UartPort::OnRxDmaInterrupt() noexcept {
  if (!initialized_ || !rx_)
    return;
  const auto flags = config_.rx.TakeFlags();
  if (flags & DMA_ISR_TEIF1)
    Fault(0);
  else if (flags & (DMA_ISR_HTIF1 | DMA_ISR_TCIF1))
    Receive();
}

void UartPort::Receive() noexcept {
  if (!rx_requested_ || diagnostics_.recovery_pending)
    return;
  // HT/TC 和 IDLE 可能同时挂起。统一读取实时位置，避免假回绕。
  const auto remaining =
      LL_DMA_GetDataLength(config_.rx.dma, config_.rx.number);
  if (remaining > sizeof rx_->dma) {
    Fault(0);
    return;
  }
  const auto end = (sizeof rx_->dma - remaining) % sizeof rx_->dma;
  if (end < position_) {
    Enqueue(rx_->dma + position_, sizeof rx_->dma - position_);
    position_ = 0;
  }
  Enqueue(rx_->dma + position_, end - position_);
  position_ = end;
}

void UartPort::Enqueue(const std::uint8_t *data, std::size_t len) noexcept {
  while (len) { // 每段不超过一个 DMA 环，最多两次
    Packet packet{};
    packet.len = len > kPacketPayloadSize ? kPacketPayloadSize : len;
    std::memcpy(packet.data, data, packet.len);
    if (!rx_->queue.Push(packet)) {
      diagnostics_.dropped_bytes += len;
      return;
    }
    data += packet.len;
    len -= packet.len;
  }
}

bool UartPort::Read(Packet &packet) noexcept {
  InterruptGuard guard;
  return rx_ && !diagnostics_.recovery_pending && rx_->queue.Pop(packet);
}

BspStatus UartPort::Write(const std::uint8_t *data, std::size_t len,
                          std::uint32_t timeout_ms) noexcept {
  if (!data || !len || len > UINT16_MAX || timeout_ms == UINT32_MAX)
    return BspStatus::InvalidArgument;
  if (!initialized_)
    return BspStatus::NotInitialized;
  if (!(config_.uart->CR1 & USART_CR1_TE))
    return BspStatus::InvalidConfiguration;
  if (timeout_ms && __get_PRIMASK())
    return BspStatus::Busy;
  const auto state = GetDiagnostics();
  if (state.recovery_pending)
    return state.last_error;
  if (state.tx_busy)
    return BspStatus::Busy;
  const auto start = GetMilliseconds();
  auto *uart = config_.uart;
  for (std::size_t i = 0; i <= len; ++i) {
    const auto flag = i == len ? USART_SR_TC : USART_SR_TXE;
    while (!(uart->SR & flag))
      if (GetMilliseconds() - start >= timeout_ms)
        return BspStatus::Timeout;
    if (i < len)
      LL_USART_TransmitData8(uart, data[i]);
  }
  return BspStatus::Ok;
}

void UartPort::Transmit() noexcept {
  auto *uart = config_.uart;
  LL_USART_ClearFlag_TC(uart);
  ByteDma::Start(config_.tx, uart->DR, tx_[active_], lengths_[active_]);
  LL_USART_EnableDMAReq_TX(uart);
}

BspStatus UartPort::WriteDma(const std::uint8_t *data,
                             std::size_t len) noexcept {
  if (!data || !len)
    return BspStatus::InvalidArgument;
  if (!initialized_)
    return BspStatus::NotInitialized;
  if (!(config_.uart->CR1 & USART_CR1_TE) || !tx_capacity_)
    return BspStatus::InvalidConfiguration;
  if (len > tx_capacity_)
    return BspStatus::InvalidArgument;
  unsigned slot;
  {
    InterruptGuard guard;
    if (diagnostics_.recovery_pending)
      return diagnostics_.last_error;
    slot = diagnostics_.tx_busy ? active_ ^ 1U : active_;
    if (lengths_[slot])
      return BspStatus::Busy;
  }
  // 单前台尚未发布长度，ISR 即使完成上一笔，也只会让该空槽变为当前槽。
  std::memcpy(tx_[slot], data, len);
  InterruptGuard guard;
  if (diagnostics_.recovery_pending)
    return diagnostics_.last_error;
  lengths_[slot] = len;
  if (diagnostics_.tx_busy)
    return BspStatus::Ok;
  diagnostics_.tx_busy = true;
  Transmit();
  return BspStatus::Ok;
}

void UartPort::OnTxDmaInterrupt() noexcept {
  if (!initialized_ || !tx_capacity_)
    return;
  const auto flags = config_.tx.TakeFlags();
  if (flags & DMA_ISR_TEIF1) {
    Fault(0);
  } else if ((flags & DMA_ISR_TCIF1) && diagnostics_.tx_busy) {
    LL_USART_DisableDMAReq_TX(config_.uart);
    ByteDma::Stop(config_.tx);
    config_.uart->CR1 |= USART_CR1_TCIE; // 最后一个字节还可能在移位寄存器
  }
}

void UartPort::OnInterrupt() noexcept {
  if (!initialized_)
    return;
  auto *uart = config_.uart;
  const auto sr = uart->SR;
  if (rx_requested_ && (sr & (USART_SR_IDLE | kErrors))) {
    LL_USART_ClearFlag_IDLE(uart);
    if (sr & kErrors) {
      Fault(sr & kErrors);
      return;
    }
    Receive();
  }
  if (!(sr & USART_SR_TC) || !(uart->CR1 & USART_CR1_TCIE))
    return;
  uart->CR1 &= ~USART_CR1_TCIE;
  lengths_[active_] = 0;
  active_ ^= 1U;
  diagnostics_.tx_busy = lengths_[active_] != 0;
  if (diagnostics_.tx_busy)
    Transmit();
}

void UartPort::Fault(std::uint32_t error) noexcept {
  StopTransfers();
  ++diagnostics_.errors;
  diagnostics_.last_error = BspStatus::HardwareError;
  diagnostics_.last_uart_error = error;
  diagnostics_.recovery_pending = true;
}

BspStatus UartPort::Service() noexcept {
  {
    InterruptGuard guard;
    if (!initialized_)
      return BspStatus::NotInitialized;
    if (!diagnostics_.recovery_pending)
      return BspStatus::Ok;
  }
  // Fault 已停止 DMA，恢复完成前 Receive 不生产数据。
  std::uint32_t dropped = 0;
  Packet packet;
  while (rx_ && rx_->queue.Pop(packet))
    dropped += packet.len;
  InterruptGuard guard;
  diagnostics_.dropped_bytes += dropped;
  lengths_[0] = lengths_[1] = 0;
  diagnostics_.tx_busy = false;
  const auto status = rx_requested_ ? StartReceive() : BspStatus::Ok;
  diagnostics_.recovery_pending = !IsOk(status);
  return status;
}

UartPort::Diagnostics UartPort::GetDiagnostics() const noexcept {
  InterruptGuard guard;
  return diagnostics_;
}
