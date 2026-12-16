#pragma once

#include <cstdint>

// 右手系，输入须在同一坐标系。无加速度时相对起点，带重力时仅航向相对起点。
class GyroAttitude final {
public:
  struct Rates {
    float x, y, z; // °/s，机体系角速度，不是三个欧拉角的导数
  };
  struct SpecificForce {
    float x, y, z; // g，水平静止时 Z 轴约 +1
  };
  struct Quaternion {
    float w{1.f}, x{}, y{}, z{}; // 机体系 → 参考系，融合时参考系 Z 向上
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
    float reference_g{}; // 校准窗口的比力模长，纯积分时为零
    bool gravity_used{}; // 本帧是否完成重力对齐或修正
  };

  // 演示参数。首帧 dt_s 可为零，此后按连续有效样本之间的实际秒数积分。
  static constexpr unsigned kCalibrationSamples = 100;
  static constexpr float kMaxDtS = 0.030f;

  // 清除零偏和姿态，重新静止标定。跟踪中断后须 Reset 才能重新跟踪。
  void Reset() noexcept { *this = GyroAttitude{}; }
  // 每个新样本调用一次。无新样本时调用 CheckAge，不重复积分旧数据。
  // 输入非有限或达到量程边缘时停止跟踪。仅 Tracking 的四元数可用。
  void Update(Rates raw_dps, float dt_s) noexcept;
  // 切换模式前调用 Reset。启动须静止，跟踪中不可信的比力只跳过纠偏。
  void UpdateWithGravity(Rates raw_dps, SpecificForce force_g,
                         float dt_s) noexcept;
  void CheckAge(float elapsed_s) noexcept;
  [[nodiscard]] const State &GetState() const noexcept { return state_; }

private:
  void Interrupt(Phase reason) noexcept;
  void Step(Rates sample, const SpecificForce *force, float dt_s) noexcept;
  void Calibrate(Rates sample, const SpecificForce *force) noexcept;
  void AlignToGravity() noexcept;
  void CorrectTilt(SpecificForce force, float dt_s) noexcept;
  void UpdateEuler() noexcept;
  void Integrate(float dt_s) noexcept;
  State state_{};
  Rates sum_{}, first_{};
  SpecificForce force_sum_{}, first_force_{};
};
