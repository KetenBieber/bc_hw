#include "uart_app.hpp"
#include "Hardware.hpp"

void UartApp::Echo() noexcept {
  static_assert(Board::kUartTxBytes >= UartPort::kPacketPayloadSize);
  static UartPort::Packet packet{};
  auto &port = Hardware::uart;
  if (!packet.len && !port.Read(packet))
    return;

  // 双槽都忙时保留当前块，下轮先重试，避免后续数据越过它。
  if (port.WriteDma(packet.data, packet.len) != BspStatus::Busy)
    packet.len = 0;
}
