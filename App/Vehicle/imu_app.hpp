#pragma once
#include "BspStatus.hpp"

#ifdef BC_HW_IRQ_TIMING
#include <cstdint>
// 前台单写，供 SWD 查看。时间为 DWT 周期，slowest 保留响应最慢帧的各段。
struct ImuTiming {
  struct Frame {
    std::uint32_t sequence;
    std::uint32_t dispatch;   // DRDY 回调到接单
    std::uint32_t update;     // 姿态计算窗口，含抢占
    std::uint32_t update_irq; // 调用内已包围的 IRQ 和 PendSV 区间
    std::uint32_t response;   // DRDY 回调到更新返回
  } last{}, slowest{};
  std::uint32_t updates{}, max_dispatch{}, max_failed_response{};
};
extern ImuTiming imu_perf;
#endif

namespace ImuApp {
// 平台就绪后调用一次。注册 DRDY 并记录上电等待起点。
[[nodiscard]] BspStatus Init() noexcept;
// 每轮前台推进 DMA。返回 true 表示事务已收尾，含无新帧和读失败。
[[nodiscard]] bool Service() noexcept;
// 仅在控制节拍后推进未完成的配置及重试。
void Configure() noexcept;
} // namespace ImuApp
