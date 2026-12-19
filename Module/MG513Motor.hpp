/**
 * @file MG513Motor.hpp
 * @author Keten (2863861004@qq.com)
 * @brief MG513系列电机模块封装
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
#include "EncoderInterface.hpp"
#include "TB6612.hpp"

class MG513Motor final {
public:
  struct Config {
    // 输出轴转一整圈对应的计数，已包含减速比和正交解码倍频。
    float counts_per_turn;
    bool reverse_encoder; // 只改变反馈位置和转速的正负号
    bool reverse_drive;   // 只改变发给驱动器的方向
  };
  MG513Motor(Config config, EncoderInterface &encoder, TB6612 &driver) noexcept
      : config_(config), encoder_(encoder), driver_(driver) {}
  MG513Motor(const MG513Motor &) = delete;
  MG513Motor &operator=(const MG513Motor &) = delete;
  // Call after both dependencies are running. Repeated Init keeps the origin.
  [[nodiscard]] BspStatus Init() noexcept;
  // 重新建立测速起点，保留位置原点。成功后单拍转速清零。
  [[nodiscard]] BspStatus RebaseSpeed() noexcept;
  // 上次成功采样的前进计数，相对 Init 原点。
  [[nodiscard]] std::int64_t Count() const noexcept {
    return ForwardDelta(previous_, origin_);
  }
  // dt_s 为距 Init、RebaseSpeed 或上次成功采样的实际秒数。
  // 成功后可读取输出轴累计圈数和本次区间平均转速，失败时保留上次结果。
  [[nodiscard]] BspStatus Update(float dt_s) noexcept;
  [[nodiscard]] BspStatus SetDrive(std::int16_t permille) noexcept;
  [[nodiscard]] float PositionTurns() const noexcept {
    return initialized_ ? static_cast<float>(Count()) / config_.counts_per_turn
                        : 0.f;
  }
  [[nodiscard]] float SpeedRpm() const noexcept { return rpm_; }

private:
  std::int64_t ForwardDelta(std::int64_t count,
                            std::int64_t base) const noexcept {
    return config_.reverse_encoder ? base - count : count - base;
  }

  const Config config_;
  EncoderInterface &encoder_;
  TB6612 &driver_;
  bool initialized_{false};
  std::int64_t origin_{0}, previous_{0};
  float rpm_{0};
};
