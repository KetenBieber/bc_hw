#pragma once
#include "EncoderInterface.hpp"
#include <atomic>

// F103: TIM1_UP -> TIM2/4 ITR0 -> IC3 -> DMA1 channels 1/5.
// 单消费者读取。编码器、PWM 和 DMA1 时钟在借用期间保持运行。
class EncoderDmaPair final {
public:
  static constexpr unsigned kSampleHz = 20000, kBlockSize = 100;
  // positions 只在 Read 回调内有效。previous 是前一块末点，首块用首点。
  struct Block {
    const volatile std::uint16_t *positions;
    std::uint16_t previous;
    std::uint64_t start_ticks;

    bool IsFirst() const noexcept { return start_ticks == 0; }
    unsigned Intervals() const noexcept {
      return IsFirst() ? kBlockSize - 1 : kBlockSize;
    }
  };
  EncoderDmaPair(EncoderInterface &left, EncoderInterface &right) noexcept
      : left_(left), right_(right) {}
  EncoderDmaPair(const EncoderDmaPair &) = delete;
  EncoderDmaPair &operator=(const EncoderDmaPair &) = delete;
  ~EncoderDmaPair() { Disable(); }
  // 重复启用保留进度。关闭后再启用从第一块开始。
  // 无回调时保留轮询。中断模式由后到的通道通知同一块序号，异常单独上报。
  using Notify = void (*)(std::uint32_t, BspStatus) noexcept;
  [[nodiscard]] BspStatus Enable(Notify notify = nullptr) noexcept;
  void OnDmaInterrupt(bool right) noexcept;
  void Disable() noexcept;
  [[nodiscard]] bool Matches(const EncoderInterface &left,
                             const EncoderInterface &right) const noexcept {
    return &left == &left_ && &right == &right_;
  }
  // 中断模式必须传入 Notify 给出的序号。轮询模式省略。读取后复查覆盖，仅 Ok 才能提交。
  template <class Reader> [[nodiscard]] BspStatus Read(Reader read, std::uint32_t sequence = 0) noexcept {
    if (!active_)
      return BspStatus::NotInitialized;
    if (notify_) {
      if (sequence == consumed_)
        return BspStatus::Busy;
      reading_ = sequence;
      second_ = !(sequence & 1U);
      // 跳拍后用新块首点重建历史，不把跨块位移当作 5 ms 内的位移。
      if (sequence != consumed_ + 1U)
        ticks_ = 0;
    }
    if (auto status = CheckBlock(true); !IsOk(status))
      return status;
    const auto *l = left_ring_ + (second_ ? kBlockSize : 0);
    const auto *r = right_ring_ + (second_ ? kBlockSize : 0);
    read(Block{l, ticks_ ? left_last_ : l[0], ticks_},
         Block{r, ticks_ ? right_last_ : r[0], ticks_});
    const auto left_last = l[kBlockSize - 1];
    const auto right_last = r[kBlockSize - 1];
    if (auto status = CheckBlock(false); !IsOk(status))
      return status;
    left_last_ = left_last;
    right_last_ = right_last;
    consumed_ = reading_;
    ticks_ += kBlockSize;
    second_ = !second_;
    return BspStatus::Ok;
  }

private:
  BspStatus CheckBlock(bool begin) noexcept;
  EncoderInterface &left_, &right_;
  TIM_HandleTypeDef *left_tim_{}, *right_tim_{};
  volatile std::uint16_t left_ring_[2 * kBlockSize]{},
      right_ring_[2 * kBlockSize]{};
  std::uint16_t left_last_{}, right_last_{};
  std::uint64_t ticks_{};
  Notify notify_{};
  // 每个序号仅由对应通道 ISR 写。PendSV 读块前后均核对。
  std::atomic<std::uint32_t> completed_[2]{};
  std::uint32_t reading_{}, consumed_{};
  bool active_{}, second_{};
};
