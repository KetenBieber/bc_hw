/**
 * @file MPU6050.hpp
 * @author Keten (2863861004@qq.com)
 * @brief IMU模块接口设计
 * @version 0.1
 * @date 2026-08-05
 *
 * @copyright Copyright (c) 2026
 *
 * @attention :
 * @note :
 * @versioninfo :
 */
#pragma once
#include "HardwareI2C.hpp"
#include "SoftwareI2C.hpp"

// 显式选择 MPU6050<SoftwareI2C> 或 MPU6050<HardwareI2C>，同组引脚只用一种后端。
// 只由一个前台调用者使用。借用的总线须比设备对象存活更久，事务由 App 串行安排。
template <typename Bus> class MPU6050 final {
public:
  struct Sample {
    // 芯片坐标系原始计数，未校准。加速度 16384 LSB/g，角速度 131 LSB/(°/s)。
    std::int16_t ax, ay, az, temperature, gx, gy, gz;
  };
  explicit MPU6050(Bus &bus, std::uint8_t address) noexcept
      : bus_(bus), address_(address) {}
  MPU6050(const MPU6050 &) = delete;
  MPU6050 &operator=(const MPU6050 &) = delete;
  // App 须先完成供电启动等待和总线初始化。地址为未左移的 0x68 或 0x69。
  // 成功后芯片按 100 Hz 采样，重复 Init 不访问总线。失败可完整重试。
  [[nodiscard]] BspStatus Init() noexcept;
  // 同步读取最新一帧，不保证逐帧交付。未初始化返回 NotInitialized。
  // Busy 表示总线忙或无新帧，稍后再试。仅 Ok 更新 sample，其他错误原样传递。
  [[nodiscard]] BspStatus Read(Sample &sample) noexcept;

  // 仅硬件总线支持。启动成功后须持续调用 TakeRead，直至返回 true。
  // 设备及总线在此期间须保持存活。仅 result 为 Ok 时更新 sample。
  [[nodiscard]] BspStatus BeginRead() noexcept;
  [[nodiscard]] bool TakeRead(Sample &sample, BspStatus &result) noexcept;

private:
  static BspStatus Decode(const std::uint8_t *data, Sample &sample) noexcept;
  std::uint8_t frame_[15]{};
  bool pending_{false};
  Bus &bus_;
  const std::uint8_t address_;
  bool initialized_{false};
};

template <> BspStatus MPU6050<HardwareI2C>::BeginRead() noexcept;
template <> bool MPU6050<HardwareI2C>::TakeRead(Sample &, BspStatus &) noexcept;
template <> BspStatus MPU6050<SoftwareI2C>::BeginRead() noexcept = delete;
template <> bool MPU6050<SoftwareI2C>::TakeRead(Sample &, BspStatus &) noexcept = delete;
