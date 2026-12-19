#include "MPU6050.hpp"

namespace {
constexpr std::uint8_t kWhoAmI = 0x75;
constexpr std::uint8_t kExpectedId = 0x68; // AD0 只影响总线地址
constexpr std::uint8_t kIntStatus = 0x3A;
constexpr std::uint8_t kDataReady = 0x01;

struct RegisterSetting {
  std::uint8_t reg;
  std::uint8_t value;
};

// 先唤醒并选择时钟，再配置滤波和分频，最后允许轮询数据就绪位。
constexpr RegisterSetting kInitSequence[] = {
    {0x6B, 0x01},       // PWR_MGMT_1：X 轴陀螺仪 PLL
    {0x6C, 0x00},       // PWR_MGMT_2：启用全部轴
    {0x1A, 0x03},       // CONFIG：DLPF_CFG=3，关闭外部同步
    {0x19, 0x09},       // SMPLRT_DIV：1 kHz / (1 + 9) = 100 Hz
    {0x1B, 0x00},       // GYRO_CONFIG：±250 °/s
    {0x1C, 0x00},       // ACCEL_CONFIG：±2 g
    {0x38, kDataReady}, // INT_ENABLE：DATA_RDY_EN
};

std::int16_t SignedWord(const std::uint8_t *data) noexcept {
  const int word = (data[0] << 8) | data[1];
  return static_cast<std::int16_t>(word >= 32768 ? word - 65536 : word);
}
} // namespace

template <typename Bus>
BspStatus MPU6050<Bus>::Init(Profile profile) noexcept {
  if (initialized_)
    return profile == profile_ ? BspStatus::Ok : BspStatus::Busy;
  if (address_ != 0x68 && address_ != 0x69)
    return BspStatus::InvalidArgument;
  if (!bus_.IsInitialized())
    return BspStatus::NotInitialized;

  std::uint8_t id{};
  auto status = bus_.ReadRegister(address_, kWhoAmI, &id, 1);
  if (!IsOk(status))
    return status;
  if (id != kExpectedId)
    return BspStatus::DeviceMismatch;

  // 中途失败可能已改变部分寄存器。保持未初始化，下次从身份检查重新开始。
  for (const auto &setting : kInitSequence) {
    auto value = setting.value;
    if (profile == Profile::DataReady500Hz) {
      if (setting.reg == 0x1A)
        value = 2;
      if (setting.reg == 0x19)
        value = 1; // 1 kHz / 2
      if (setting.reg == 0x38) {
        const std::uint8_t pulse = 0; // 高有效，推挽，非锁存
        status = bus_.WriteRegister(address_, 0x37, &pulse, 1);
        if (!IsOk(status))
          return status;
      }
    }
    status = bus_.WriteRegister(address_, setting.reg, &value, 1);
    if (!IsOk(status))
      return status;
  }
  profile_ = profile;
  initialized_ = true;
  return BspStatus::Ok;
}

template <typename Bus>
BspStatus MPU6050<Bus>::Read(Sample &sample) noexcept {
  if (!initialized_)
    return BspStatus::NotInitialized;
  // 一次读出状态和七个大端有符号数。传输失败或无新帧时不覆盖旧样本。
  std::uint8_t data[15]{};
  const auto status =
      bus_.ReadRegister(address_, kIntStatus, data, sizeof data);
  if (!IsOk(status))
    return status;
  return Decode(data, sample);
}

template <> BspStatus MPU6050<HardwareI2C>::BeginRead() noexcept {
  if (!initialized_)
    return BspStatus::NotInitialized;
  if (pending_)
    return BspStatus::Busy;
  constexpr std::uint32_t kTimeoutMs = 5; // 100 kHz 下约 1.6 ms，留出调度余量
  const auto status = bus_.BeginReadRegister(address_, kIntStatus, frame_,
                                              sizeof frame_, kTimeoutMs);
  pending_ = IsOk(status);
  return status;
}

template <>
bool MPU6050<HardwareI2C>::TakeRead(Sample &sample, BspStatus &result) noexcept {
  if (!pending_ || !bus_.TakeResult(result))
    return false;
  pending_ = false;
  if (IsOk(result))
    result = Decode(frame_, sample);
  return true;
}

template <typename Bus>
BspStatus MPU6050<Bus>::Decode(const std::uint8_t *data, Sample &sample) noexcept {
  if (!(data[0] & kDataReady))
    return BspStatus::Busy;
  sample = {SignedWord(data + 1), SignedWord(data + 3), SignedWord(data + 5),
            SignedWord(data + 7), SignedWord(data + 9), SignedWord(data + 11),
            SignedWord(data + 13)};
  return BspStatus::Ok;
}

template class MPU6050<SoftwareI2C>;
template class MPU6050<HardwareI2C>;
