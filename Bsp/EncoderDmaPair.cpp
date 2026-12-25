#include "EncoderDmaPair.hpp"
#include "InterruptGuard.hpp"
#include "TimerClock.hpp"

namespace {
static_assert(std::atomic<std::uint32_t>::is_always_lock_free);
// CCMR2 低字节和 CCER 第三个四位字段分别属于 CH3。
constexpr unsigned kMode3 = 0xffU, kControl3 = 0xf00U;
// 触发器 CH2 只使用冻结比较，禁止外部输出。
constexpr unsigned kMode2 = 0xff00U, kControl2 = 0xf0U;
constexpr auto kTransfer =
    DMA_CCR_CIRC | DMA_CCR_MINC | DMA_CCR_PSIZE_0 | DMA_CCR_MSIZE_0;

bool ClockReady(TIM_TypeDef *trigger, unsigned sample_hz) noexcept {
  const auto hz = TimerClockHz(trigger);
  return (trigger->CR1 & (TIM_CR1_CEN | TIM_CR1_DIR | TIM_CR1_CMS |
                          TIM_CR1_OPM | TIM_CR1_UDIS)) == TIM_CR1_CEN &&
         !(trigger->SMCR & (TIM_SMCR_SMS | TIM_SMCR_ECE)) &&
         (!IS_TIM_ADVANCED_INSTANCE(trigger) || !trigger->RCR) &&
         trigger->ARR >= 4U && // 半周期比较后、最后四分之一周期前须有可用计数
         hz == (trigger->PSC + 1ULL) * (trigger->ARR + 1ULL) * sample_hz;
}

BspStatus Check(const TIM_TypeDef &t, const DMA_Channel_TypeDef &dma) noexcept {
  if (!(t.CR1 & TIM_CR1_CEN) ||
      (t.CCER & (TIM_CCER_CC1E | TIM_CCER_CC2E)) !=
          (TIM_CCER_CC1E | TIM_CCER_CC2E) ||
      t.PSC || t.ARR != 65535 ||
      (t.SMCR & (TIM_SMCR_TS | TIM_SMCR_SMS | TIM_SMCR_ECE)) !=
          LL_TIM_ENCODERMODE_X4_TI12 ||
      (t.CCMR1 & (TIM_CCMR1_CC1S | TIM_CCMR1_CC2S)) !=
          (TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0))
    return BspStatus::InvalidConfiguration;
  // CH3 必须允许直接设置捕获，不能重写正在搬运的 CNDTR。
  if ((dma.CCR & DMA_CCR_EN) || (t.CCMR2 & kMode3) || (t.CCER & kControl3) ||
      (t.CR2 & TIM_CR2_CCDS) || (t.DIER & (TIM_DIER_CC3IE | TIM_DIER_CC3DE)))
    return BspStatus::ResourceConflict;
  return BspStatus::Ok;
}
void Arm(TIM_TypeDef *h, DMA_Channel_TypeDef &dma, volatile std::uint16_t *ring,
         unsigned size, bool interrupt) noexcept {
  auto &t = *h;
  dma.CPAR = reinterpret_cast<std::uintptr_t>(&t.CCR3);
  dma.CMAR = reinterpret_cast<std::uintptr_t>(ring);
  dma.CNDTR = 2 * size;
  dma.CCR =
      kTransfer | (interrupt ? DMA_CCR_HTIE | DMA_CCR_TCIE | DMA_CCR_TEIE : 0U);
  dma.CCR |= DMA_CCR_EN;
  t.CCMR2 |= TIM_CCMR2_CC3S;
  LL_TIM_ClearFlag_CC3(h);
  LL_TIM_ClearFlag_CC3OVR(h);
  t.CCER |= TIM_CCER_CC3E;
}

// 先越过本周期比较点，再同时接入下一次更新和后续比较。
// 只在启动时轮询。即使计数器停滞，最多检查一个采样周期对应的 CPU 周期数次。
bool StartTriggers(TIM_TypeDef *trigger, unsigned sample_hz) noexcept {
  const auto period = trigger->ARR + 1U;
  const auto compare = period / 2U;
  trigger->CCR2 = compare;
  const auto attempts = SystemCoreClock / sample_hz;
  for (unsigned i = 0; i < attempts; ++i) {
    const auto count = trigger->CNT;
    if (count <= compare || count >= period - period / 4U)
      continue;
    InterruptGuard guard;
    // 前台可能在读取 CNT 后被抢占。重新确认相位，至少留出四分之一周期。
    const auto before = trigger->CNT;
    if (before > compare && before < period - period / 4U) {
      LL_TIM_ClearFlag_CC2(trigger);
      trigger->DIER |= TIM_DIER_CC2DE;
      trigger->CR2 |= TIM_CR2_MMS_1;
      const bool aligned = trigger->CNT >= before;
      return aligned;
    }
  }
  return false;
}
void Release(TIM_TypeDef *h, DMA_Channel_TypeDef &dma) noexcept {
  auto &t = *h;
  t.CCER &= ~TIM_CCER_CC3E;
  t.DIER &= ~TIM_DIER_CC3DE;
  dma.CCR &= ~DMA_CCR_EN;
  dma.CCR = 0;
  dma.CPAR = 0;
  dma.CMAR = 0;
  dma.CNDTR = 0;
  LL_TIM_ClearFlag_CC3(h);
  LL_TIM_ClearFlag_CC3OVR(h);
  t.CCMR2 &= ~TIM_CCMR2_CC3S;
}
} // namespace

BspStatus EncoderDmaPair::Enable(Notify notify) noexcept {
  if (active_)
    return !notify || notify == notify_ ? BspStatus::Ok
                                        : BspStatus::ResourceConflict;
  if (!left_.IsRunning() || !right_.IsRunning())
    return BspStatus::NotInitialized;
  auto *trigger = config_.trigger;
  if (!IS_TIM_INSTANCE(trigger) || !config_.sample_hz ||
      !config_.left_dma.Valid() || !config_.right_dma.Valid() ||
      config_.left_dma.dma != config_.right_dma.dma)
    return BspStatus::InvalidArgument;
  if (!(RCC->AHBENR & RCC_AHBENR_DMA1EN) ||
      !ClockReady(trigger, config_.sample_hz))
    return BspStatus::InvalidConfiguration;
  if ((trigger->CR2 & (TIM_CR2_MMS | TIM_CR2_CCDS)) ||
      (trigger->DIER & (TIM_DIER_CC2IE | TIM_DIER_CC2DE)) ||
      (trigger->CCMR1 & kMode2) || (trigger->CCER & kControl2))
    return BspStatus::ResourceConflict;
  if (auto s = Check(*left_.timer_, *config_.left_dma.Registers()); !IsOk(s))
    return s;
  if (auto s = Check(*right_.timer_, *config_.right_dma.Registers()); !IsOk(s))
    return s;
  notify_ = notify;
  completed_[0] = completed_[1] = 0;
  consumed_ = reading_ = 0;
  ticks_ = 0;
  second_ = false;
  config_.left_dma.dma->IFCR = BothFlags(DMA_IFCR_CGIF1);
  Arm(left_.timer_, *config_.left_dma.Registers(), left_ring_, block_size_,
      notify_);
  Arm(right_.timer_, *config_.right_dma.Registers(), right_ring_, block_size_,
      notify_);
  // 右路只锁存，由触发器 CH2 请求 DMA。
  left_.timer_->DIER |= TIM_DIER_CC3DE;
  active_ = true;
  if (!StartTriggers(trigger, config_.sample_hz)) {
    Disable();
    return BspStatus::Timeout;
  }
  return BspStatus::Ok;
}

void EncoderDmaPair::Disable() noexcept {
  if (!active_)
    return;
  auto *trigger = config_.trigger;
  InterruptGuard guard;
  active_ = false;
  trigger->DIER &= ~TIM_DIER_CC2DE;
  trigger->CR2 &= ~TIM_CR2_MMS;
  trigger->CCR2 = 0;
  LL_TIM_ClearFlag_CC2(trigger);
  Release(left_.timer_, *config_.left_dma.Registers());
  Release(right_.timer_, *config_.right_dma.Registers());
  config_.left_dma.dma->IFCR = BothFlags(DMA_IFCR_CGIF1);
}

void EncoderDmaPair::OnDmaInterrupt(bool right) noexcept {
  if (!active_ || !notify_)
    return;
  const auto channel = right ? config_.right_dma : config_.left_dma;
  const auto flags = channel.TakeFlags();
  if (!flags)
    return;
  constexpr auto ht = DMA_ISR_HTIF1, tc = DMA_ISR_TCIF1, te = DMA_ISR_TEIF1;
  if (flags & te) {
    notify_(0, BspStatus::HardwareError);
    return;
  }
  const auto previous = completed_[right].load(std::memory_order_relaxed);
  // 两个标志同时积压时只能从剩余传输数判断最近完成的半区。
  const bool both = (flags & (ht | tc)) == (ht | tc);
  bool half = flags & ht;
  if (both) {
    const auto remaining = channel.Registers()->CNDTR;
    half = remaining && remaining <= block_size_;
  }
  if (!both && half == bool(previous & 1U)) {
    notify_(0, BspStatus::HardwareError);
    return;
  }
  // 单标志前进一步。双标志至少前进两步，按奇偶对齐最近半区。
  auto sequence = previous + (both ? 2U : 1U);
  if (half != bool(sequence & 1U))
    ++sequence;
  completed_[right].store(sequence, std::memory_order_release);
  // 同一抢占优先级，两个处理函数不会相互嵌套。只有后完成的通道匹配。
  if (completed_[!right].load(std::memory_order_acquire) == sequence)
    notify_(sequence, BspStatus::Ok);
}

BspStatus EncoderDmaPair::CheckBlock(bool begin) noexcept {
  if (!begin)
    __DMB();
  auto *trigger = config_.trigger;
  const auto ready = BothFlags(second_ ? DMA_ISR_TCIF1 : DMA_ISR_HTIF1);
  const auto overwrite = BothFlags(second_ ? DMA_ISR_HTIF1 : DMA_ISR_TCIF1);
  auto check = [&](unsigned flags) {
    if ((flags & BothFlags(DMA_ISR_TEIF1)) ||
        ((left_.timer_->SR | right_.timer_->SR) & TIM_SR_CC3OF) ||
        !(trigger->CR1 & TIM_CR1_CEN) ||
        (trigger->CR2 & (TIM_CR2_MMS | TIM_CR2_CCDS)) != TIM_CR2_MMS_1 ||
        !(trigger->DIER & TIM_DIER_CC2DE) ||
        !(left_.timer_->DIER & TIM_DIER_CC3DE) ||
        (right_.timer_->DIER & TIM_DIER_CC3DE) ||
        trigger->CCR2 != (trigger->ARR + 1U) / 2U ||
        !(left_.timer_->CR1 & TIM_CR1_CEN) || !(right_.timer_->CR1 & TIM_CR1_CEN) ||
        !(config_.left_dma.Registers()->CCR & DMA_CCR_EN) ||
        !(config_.right_dma.Registers()->CCR & DMA_CCR_EN))
      return BspStatus::HardwareError;
    if (notify_) {
      if ((flags & overwrite) ||
          completed_[0].load(std::memory_order_acquire) != reading_ ||
          completed_[1].load(std::memory_order_acquire) != reading_)
        return BspStatus::Timeout;
    } else if (flags & overwrite)
      return BspStatus::Timeout;
    return BspStatus::Ok;
  };
  const auto flags = config_.left_dma.dma->ISR;
  if (auto s = check(flags); !IsOk(s)) {
    if (!notify_)
      Disable();
    return s;
  }
  if (begin) {
    if (!notify_) {
      if ((flags & ready) != ready)
        return BspStatus::Busy;
      config_.left_dma.dma->IFCR = ready;
    }
    __DMB();
  }
  return BspStatus::Ok;
}
