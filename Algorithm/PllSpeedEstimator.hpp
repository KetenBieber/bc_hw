#pragma once
#include <cstdint>

// 单轴二阶锁相环。调用方串行提供方向一致的累计计数和对应采样间隔。
class PllSpeedEstimator final {
public:
  struct Config {
    float kp; // s^-1，有限正数
    float ki; // s^-2，有限正数
  };
  enum class Status {
    Ok, NotReset, InvalidGain, InvalidInterval, UnstableStep, NumericError
  };

  explicit constexpr PllSpeedEstimator(Config config) noexcept : config_(config) {}

  // 以当前计数定基，清除位置残差和速度。重复调用重新开始。
  void Reset(std::int64_t count) noexcept;

  // h = dt_s 须有限且为正，2*kp*h + ki*h*h < 4。
  // 首个完整区间即可输出有符号 count/s，未限幅。失败不修改状态和输出，
  // 下次须覆盖自上次成功以来的完整区间，或由调用方重新 Reset。
  [[nodiscard]] Status Update(std::int64_t count, float dt_s,
                              float &counts_per_s) noexcept;

private:
  const Config config_;
  std::int64_t previous_count_{};
  float residual_{}, speed_{};
  bool ready_{};
};
