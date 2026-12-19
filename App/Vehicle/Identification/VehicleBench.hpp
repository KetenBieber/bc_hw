#pragma once
#include "Trial.hpp"

namespace MotorId {

// J-Scope 只观察当前拍。elapsed_us 最后更新，调试器读取不保证整组原子性。
namespace Scope {
extern volatile std::uint32_t elapsed_us;
extern volatile std::int32_t encoder_count;
extern volatile float supply_voltage;
extern volatile std::int16_t duty_permille;
extern volatile float speed_rpm;
} // namespace Scope

enum class Wheel { Left, Right };

// 仅在前台独占两桥、ADC 和编码器时使用。构造不触及硬件。
class VehicleBench final {
public:
  [[nodiscard]] bool Begin(Wheel wheel, Settings settings, const Segment *plan,
                           std::size_t length) noexcept;
  [[nodiscard]] bool Tick() noexcept;
  [[nodiscard]] bool Cancel() noexcept;
  const Trial &Run() const noexcept { return trial_; }

private:
  bool StopBoth() noexcept;
  std::uint32_t previous_us_{};
  bool sampled_{};
  bool WriteDrive(std::int16_t duty) noexcept;
  Trial trial_;
  Wheel wheel_{Wheel::Left};
};

} // namespace MotorId
