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
};

class ImuSampler final {
public:
  explicit ImuSampler(MPU6050<HardwareI2C> &sensor) : sensor_(sensor) {}
  [[nodiscard]] bool Pending() const noexcept { return pending_; }
  void Begin() noexcept;
  [[nodiscard]] bool Poll(DWTInterface &clock, ImuData &data) noexcept;

private:
  MPU6050<HardwareI2C> &sensor_;
  bool pending_{};
  std::uint64_t begin_us_{};
  std::uint32_t wait_start_ms_{};
};
