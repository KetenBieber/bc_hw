#pragma once
#include "DWTInterface.hpp"
#include "MPU6050.hpp"

// 前台采集结果。失败保留最后一帧，只有 Poll 返回 true 才能消费新数据。
struct ImuData {
  MPU6050<HardwareI2C>::Sample raw{};
  BspStatus status{BspStatus::NotInitialized};
  BspStatus last_error{BspStatus::Ok};
  bool configured{};
  std::uint32_t configured_ms{}, timestamp_ms{};
  std::uint32_t init_attempts{}, samples{}, busy{}, errors{};
  std::uint32_t read_us{}, max_read_us{}, interval_us{};
  std::uint64_t last_ok_us{};
  std::uint32_t coalesced{};
};

class ImuSampler final {
public:
  explicit ImuSampler(MPU6050<HardwareI2C> &sensor) : sensor_(sensor) {}
  [[nodiscard]] bool Pending() const noexcept { return pending_; }
  void Begin() noexcept;
  [[nodiscard]] bool Poll(DWTInterface &clock, ImuData &data) noexcept;

private:
  MPU6050<HardwareI2C> &sensor_;
  bool pending_{};                // DMA 事务在途（BeginRead 已发、TakeRead 未完成）
  std::uint64_t begin_us_{};      // 本笔事务起始 DWT 时刻，用于统计 read_us
  std::uint32_t wait_start_ms_{}; // 最近一次初始化尝试的起点，配合上电/重试间隔
};
