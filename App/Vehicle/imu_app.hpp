#pragma once
#include "BspStatus.hpp"

namespace ImuApp {
// 平台就绪后调用一次。注册 DRDY 并记录上电等待起点。
[[nodiscard]] BspStatus Init() noexcept;
// 每轮前台推进 DMA。返回 true 表示事务已收尾，含无新帧和读失败。
[[nodiscard]] bool Service() noexcept;
// 仅在控制节拍后推进未完成的配置及重试。
void Configure() noexcept;
} // namespace ImuApp
