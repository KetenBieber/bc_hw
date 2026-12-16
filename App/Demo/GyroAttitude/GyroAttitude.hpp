#pragma once

#include <cstdint>

// 示例自带算法副本，使用独立命名空间，避免与接收工程的同名实现冲突。
namespace GyroDemo {
// 仅用陀螺仪估计相对姿态。轴序与传感器一致，绕正轴按右手定则为正。
class GyroAttitude final {
public:
  struct Rates {
    float x, y, z; // °/s，机体系角速度，不是三个欧拉角的导数
  };
  struct Quaternion {
    float w{1.f}, x{}, y{}, z{}; // 当前机体系 → 标定完成时的参考系
  };
  enum class Phase : std::uint8_t {
    Calibrating,
    Tracking,
    Gap,
    Saturated,
    InvalidInput
  };
  struct State {
    Phase phase{Phase::Calibrating};
    std::uint16_t calibration_samples{};
    Rates bias_dps{}, rate_dps{};
    Quaternion q{};
    // ZYX 欧拉角。俯仰 ±90°，横滚和偏航 ±180°，到边界会折返或跳变。
    float roll_deg{}, pitch_deg{}, yaw_deg{};
    bool euler_valid{};
  };

  // 演示参数。首帧 dt_s 可为零，此后按连续有效样本之间的实际秒数积分。
  static constexpr unsigned kCalibrationSamples = 100;
  static constexpr float kMaxDtS = 0.030f;

  // 清除零偏和姿态，重新静止标定。跟踪中断后须 Reset 才能重新跟踪。
  void Reset() noexcept { *this = GyroAttitude{}; }
  // 每个新样本调用一次。无新样本时调用 CheckAge，不重复积分旧数据。
  // 输入非有限或达到量程边缘时停止跟踪。仅 Tracking 的四元数可用。
  void Update(Rates raw_dps, float dt_s) noexcept;
  void CheckAge(float elapsed_s) noexcept;
  [[nodiscard]] const State &GetState() const noexcept { return state_; }

private:
  void Interrupt(Phase reason) noexcept;
  void Calibrate(Rates sample) noexcept;
  void Integrate(float dt_s) noexcept;
  State state_{};
  Rates sum_{}, first_{};
};
} // namespace GyroDemo
