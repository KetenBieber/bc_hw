/**
 * @file EncoderEdgeTiming.hpp
 * @author Keten (2863861004@qq.com)
 * @brief
 * @version 0.1
 * @date 2026-12-23
 *
 * @copyright Copyright (c) 2026
 *
 */
#pragma once
#include "EncoderInterface.hpp"
#include "EncoderSample.hpp"

class TimerInterface;

// 可选的相邻计数比较中断。只在 Enable 时借用 CH3/4，时间取自 ISR 读参考表。
class EncoderEdgeTiming final {
public:
  explicit EncoderEdgeTiming(EncoderInterface &encoder) noexcept
      : encoder_(encoder) {}
  EncoderEdgeTiming(const EncoderEdgeTiming &) = delete;
  EncoderEdgeTiming &operator=(const EncoderEdgeTiming &) = delete;
  ~EncoderEdgeTiming() { Disable(); }

  [[nodiscard]] BspStatus Enable(const TimerInterface &clock) noexcept;
  void Disable() noexcept;
  [[nodiscard]] BspStatus Read(EncoderSample &sample,
                               bool restart = false) noexcept;

private:
  static void RouteCompare(void *context) noexcept;
  void OnCompareInterrupt() noexcept;
  void ArmAdjacentCounts(std::uint16_t raw) noexcept;
  EncoderInterface &encoder_;
  TIM_HandleTypeDef *htim_{};
  const TimerInterface *clock_{};
  std::uint32_t clock_hz_{};
  EncoderEdgeRun edges_{};
  std::uint16_t last_raw_{};
};
