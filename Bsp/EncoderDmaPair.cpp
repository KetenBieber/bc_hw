#include "EncoderDmaPair.hpp"

namespace {
static_assert(std::atomic<std::uint32_t>::is_always_lock_free);
constexpr auto kHalf = DMA_ISR_HTIF1 | DMA_ISR_HTIF5;
constexpr auto kFull = DMA_ISR_TCIF1 | DMA_ISR_TCIF5;
constexpr auto kErrors = DMA_ISR_TEIF1 | DMA_ISR_TEIF5;
// CCMR2 低字节和 CCER 第三个四位字段分别属于 CH3。
constexpr unsigned kMode3 = 0xffU, kControl3 = 0xf00U;
constexpr auto kCaptureFlags = TIM_FLAG_CC3 | TIM_FLAG_CC3OF;
constexpr auto kTransfer =
    DMA_CCR_CIRC | DMA_CCR_MINC | DMA_CCR_PSIZE_0 | DMA_CCR_MSIZE_0;

bool ClockReady() noexcept {
  const auto pclk = HAL_RCC_GetPCLK2Freq();
  const auto hz = pclk == HAL_RCC_GetHCLKFreq() ? pclk : 2U * pclk;
  return (TIM1->CR1 & (TIM_CR1_CEN | TIM_CR1_DIR | TIM_CR1_CMS | TIM_CR1_OPM |
                       TIM_CR1_UDIS)) == TIM_CR1_CEN &&
         !(TIM1->SMCR & (TIM_SMCR_SMS | TIM_SMCR_ECE)) && !TIM1->RCR &&
         hz == (TIM1->PSC + 1ULL) * (TIM1->ARR + 1ULL) *
                   EncoderDmaPair::kSampleHz;
}

BspStatus Check(const TIM_TypeDef &t, const DMA_Channel_TypeDef &dma) noexcept {
  if (!(t.CR1 & TIM_CR1_CEN) ||
      (t.CCER & (TIM_CCER_CC1E | TIM_CCER_CC2E)) !=
          (TIM_CCER_CC1E | TIM_CCER_CC2E) ||
      t.PSC || t.ARR != 65535 ||
      (t.SMCR & (TIM_SMCR_TS | TIM_SMCR_SMS | TIM_SMCR_ECE)) !=
          TIM_ENCODERMODE_TI12 ||
      (t.CCMR1 & (TIM_CCMR1_CC1S | TIM_CCMR1_CC2S)) !=
          (TIM_ICSELECTION_DIRECTTI | TIM_CCMR1_CC2S_0))
    return BspStatus::InvalidConfiguration;
  // 仅借用空闲的 CH3 和复位态 DMA 通道。共享请求线不得有其他生产者。
  if (dma.CCR || (t.CCMR2 & kMode3) || (t.CCER & kControl3) ||
      (t.CR2 & TIM_CR2_CCDS) ||
      (t.DIER & (TIM_IT_CC3 | TIM_DMA_CC3 | TIM_DIER_TIE | TIM_DIER_TDE)))
    return BspStatus::ResourceConflict;
  return BspStatus::Ok;
}
void Arm(TIM_HandleTypeDef *h, DMA_Channel_TypeDef &dma,
         volatile std::uint16_t *ring, bool interrupt) noexcept {
  auto &t = *h->Instance;
  dma.CPAR = reinterpret_cast<std::uintptr_t>(&t.CCR3);
  dma.CMAR = reinterpret_cast<std::uintptr_t>(ring);
  dma.CNDTR = 2 * EncoderDmaPair::kBlockSize;
  dma.CCR = kTransfer | (interrupt ? DMA_CCR_HTIE | DMA_CCR_TCIE | DMA_CCR_TEIE : 0U);
  dma.CCR |= DMA_CCR_EN;
  t.CCMR2 |= TIM_CCMR2_CC3S;
  __HAL_TIM_CLEAR_FLAG(h, kCaptureFlags);
  t.DIER |= TIM_DMA_CC3;
  t.CCER |= TIM_CCER_CC3E;
}
void Release(TIM_HandleTypeDef *h, DMA_Channel_TypeDef &dma) noexcept {
  auto &t = *h->Instance;
  t.CCER &= ~TIM_CCER_CC3E;
  t.DIER &= ~TIM_DMA_CC3;
  dma.CCR &= ~DMA_CCR_EN;
  dma.CCR = 0;
  dma.CPAR = 0;
  dma.CMAR = 0;
  dma.CNDTR = 0;
  __HAL_TIM_CLEAR_FLAG(h, kCaptureFlags);
  t.CCMR2 &= ~TIM_CCMR2_CC3S;
}
} // namespace

BspStatus EncoderDmaPair::Enable(Notify notify) noexcept {
  if (active_)
    return !notify || notify == notify_ ? BspStatus::Ok : BspStatus::ResourceConflict;
  if (!left_.IsRunning() || !right_.IsRunning())
    return BspStatus::NotInitialized;
  if (!__HAL_RCC_DMA1_IS_CLK_ENABLED() || !ClockReady())
    return BspStatus::InvalidConfiguration;
  if ((TIM1->CR2 & TIM_CR2_MMS) || (TIM1->DIER & TIM_DIER_UDE))
    return BspStatus::ResourceConflict;
  left_tim_ = left_.BorrowChannels(this);
  if (!left_tim_)
    return BspStatus::ResourceConflict;
  right_tim_ = right_.BorrowChannels(this);
  auto fail = [&](BspStatus status) {
    left_.ReleaseChannels(this);
    if (right_tim_)
      right_.ReleaseChannels(this);
    return status;
  };
  if (!right_tim_)
    return fail(BspStatus::ResourceConflict);
  if (left_tim_->Instance != TIM2 || right_tim_->Instance != TIM4)
    return fail(BspStatus::InvalidArgument);
  if (auto s = Check(*TIM2, *DMA1_Channel1); !IsOk(s))
    return fail(s);
  if (auto s = Check(*TIM4, *DMA1_Channel5); !IsOk(s))
    return fail(s);
  notify_ = notify;
  completed_[0] = completed_[1] = 0;
  consumed_ = reading_ = 0;
  ticks_ = 0;
  second_ = false;
  DMA1->IFCR = DMA_IFCR_CGIF1 | DMA_IFCR_CGIF5;
  Arm(left_tim_, *DMA1_Channel1, left_ring_, notify_);
  Arm(right_tim_, *DMA1_Channel5, right_ring_, notify_);
  active_ = true;
  TIM1->CR2 |= TIM_TRGO_UPDATE;
  return BspStatus::Ok;
}

void EncoderDmaPair::Disable() noexcept {
  if (!active_)
    return;
  const auto mask = __get_PRIMASK();
  __disable_irq();
  active_ = false;
  TIM1->CR2 &= ~TIM_CR2_MMS;
  Release(left_tim_, *DMA1_Channel1);
  Release(right_tim_, *DMA1_Channel5);
  DMA1->IFCR = DMA_IFCR_CGIF1 | DMA_IFCR_CGIF5;
  __set_PRIMASK(mask);
  left_.ReleaseChannels(this);
  right_.ReleaseChannels(this);
}

void EncoderDmaPair::OnDmaInterrupt(bool right) noexcept {
  if (!active_ || !notify_)
    return;
  const auto ht = right ? DMA_ISR_HTIF5 : DMA_ISR_HTIF1;
  const auto tc = right ? DMA_ISR_TCIF5 : DMA_ISR_TCIF1;
  const auto te = right ? DMA_ISR_TEIF5 : DMA_ISR_TEIF1;
  const auto flags = DMA1->ISR & (ht | tc | te);
  if (!flags)
    return;
  DMA1->IFCR = flags;
  if (flags & te) {
    notify_(0, BspStatus::HardwareError);
    return;
  }
  const auto previous = completed_[right].load(std::memory_order_relaxed);
  // 两个标志同时积压时只能从剩余传输数判断最近完成的半区。
  const bool both = (flags & (ht | tc)) == (ht | tc);
  const auto remaining = (right ? DMA1_Channel5 : DMA1_Channel1)->CNDTR;
  const bool half = both ? remaining && remaining <= kBlockSize : (flags & ht);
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
  const auto ready = second_ ? kFull : kHalf;
  const auto overwrite = second_ ? kHalf : kFull;
  auto check = [&](unsigned flags) {
    if ((flags & kErrors) || ((TIM2->SR | TIM4->SR) & TIM_FLAG_CC3OF) ||
        !(TIM1->CR1 & TIM_CR1_CEN) ||
        (TIM1->CR2 & TIM_CR2_MMS) != TIM_TRGO_UPDATE ||
        !(TIM2->CR1 & TIM_CR1_CEN) || !(TIM4->CR1 & TIM_CR1_CEN) ||
        !(DMA1_Channel1->CCR & DMA_CCR_EN) ||
        !(DMA1_Channel5->CCR & DMA_CCR_EN))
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
  const auto flags = DMA1->ISR;
  if (auto s = check(flags); !IsOk(s)) {
    if (!notify_)
      Disable();
    return s;
  }
  if (begin) {
    if (!notify_) {
      if ((flags & ready) != ready)
        return BspStatus::Busy;
      DMA1->IFCR = ready;
    }
    __DMB();
  }
  return BspStatus::Ok;
}
