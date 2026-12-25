#pragma once

namespace UartApp {
// USART1 接收启动后在前台每轮调用，最多回显一个字节块。
void Echo() noexcept;
} // namespace UartApp
