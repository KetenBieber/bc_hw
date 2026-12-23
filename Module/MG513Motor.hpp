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
#include "MotorState.hpp"
#include "TB6612.hpp"

// 借用已装配的状态和驱动。读取状态不发起采样，也不推进历史。
class MG513Motor final {
public:
  MG513Motor(const MotorState &state, TB6612 &driver,
             bool reverse_drive) noexcept
      : state_(state), driver_(driver), reverse_drive_(reverse_drive) {}
  MG513Motor(const MG513Motor &) = delete;
  MG513Motor &operator=(const MG513Motor &) = delete;

  [[nodiscard]] BspStatus Init() noexcept;
  [[nodiscard]] BspStatus SetDrive(std::int16_t permille) noexcept;
  [[nodiscard]] std::int64_t Count() const noexcept { return state_.count; }
  [[nodiscard]] float PositionTurns() const noexcept { return state_.turns; }
  [[nodiscard]] float SpeedRpm() const noexcept { return state_.rpm; }

private:
  const MotorState &state_;
  TB6612 &driver_;
  const bool reverse_drive_;
  bool initialized_{};
};
