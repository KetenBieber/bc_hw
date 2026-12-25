#pragma once
#include "DmaChannel.hpp"
#include "EncoderInterface.hpp"
#include <atomic>
#include <cstddef>

// F1 双路 ITR0 锁存。App 指定触发定时器和同一 DMA 控制器上的两路请求。
// 左路用编码器 CH3 请求，右路用触发器 CH2 延迟搬运。两路都读取编码器 CCR3。
// 单消费者。触发器、编码器和缓冲区在整个采集期间保持有效。
class EncoderDmaPair final {
public:
  struct Config {
    TIM_TypeDef *trigger;
    DmaChannel left_dma, right_dma;
    unsigned sample_hz;
  };
  // positions 只在 Read 回调内有效。previous 是前一块末点，首块用首点。
  struct Block {
    const volatile std::uint16_t *positions;
    std::uint16_t previous;
    std::uint64_t start_ticks;
    unsigned size, sample_hz;

    bool IsFirst() const noexcept { return start_ticks == 0; }
    unsigned Intervals() const noexcept { return IsFirst() ? size - 1 : size; }
  };
  // 每路环形缓冲区分成两个等长半区。首块至少要有一个采样间隔。
  template <std::size_t N>
  EncoderDmaPair(Config config, EncoderInterface &left, EncoderInterface &right,
                 volatile std::uint16_t (&rings)[2][N]) noexcept
      : config_(config), left_(left), right_(right), left_ring_(rings[0]),
        right_ring_(rings[1]), block_size_(N / 2) {
    static_assert(N >= 4 && N % 2 == 0 && N <= UINT16_MAX);
  }
  EncoderDmaPair(const EncoderDmaPair &) = delete;
  EncoderDmaPair &operator=(const EncoderDmaPair &) = delete;
  ~EncoderDmaPair() { Disable(); }
  // 重复启用保留进度。关闭后再启用从第一块开始。
  // 前台启动时借用触发器 CH2 内部比较。无法等到安全相位时返回 Timeout 并释放。
  // 无回调时保留轮询。中断模式由后到的通道通知同一块序号，异常单独上报。
  using Notify = void (*)(std::uint32_t, BspStatus) noexcept;
  [[nodiscard]] BspStatus Enable(Notify notify = nullptr) noexcept;
  void OnDmaInterrupt(bool right) noexcept;
  void Disable() noexcept;
  [[nodiscard]] bool Matches(const EncoderInterface &left,
                             const EncoderInterface &right) const noexcept {
    return &left == &left_ && &right == &right_;
  }
  // 中断模式必须传入 Notify 给出的序号。轮询模式省略。读取后复查覆盖，仅 Ok
  // 才能提交。
  template <class Reader>
  [[nodiscard]] BspStatus Read(Reader read,
                               std::uint32_t sequence = 0) noexcept {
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
    const auto *l = left_ring_ + (second_ ? block_size_ : 0);
    const auto *r = right_ring_ + (second_ ? block_size_ : 0);
    read(Block{l, ticks_ ? left_last_ : l[0], ticks_, block_size_,
               config_.sample_hz},
         Block{r, ticks_ ? right_last_ : r[0], ticks_, block_size_,
               config_.sample_hz});
    const auto left_last = l[block_size_ - 1];
    const auto right_last = r[block_size_ - 1];
    if (auto status = CheckBlock(false); !IsOk(status))
      return status;
    left_last_ = left_last;
    right_last_ = right_last;
    consumed_ = reading_;
    ticks_ += block_size_;
    second_ = !second_;
    return BspStatus::Ok;
  }

private:
  BspStatus CheckBlock(bool begin) noexcept;
  std::uint32_t BothFlags(std::uint32_t flag) const noexcept {
    return config_.left_dma.FlagMask(flag) | config_.right_dma.FlagMask(flag);
  }
  const Config config_;
  EncoderInterface &left_, &right_;
  volatile std::uint16_t *const left_ring_, *const right_ring_;
  const unsigned block_size_;
  std::uint16_t left_last_{}, right_last_{};
  std::uint64_t ticks_{};
  Notify notify_{};
  // 每个序号仅由对应通道 ISR 写。PendSV 读块前后均核对。
  std::atomic<std::uint32_t> completed_[2]{};
  std::uint32_t reading_{}, consumed_{};
  bool active_{}, second_{};
};
