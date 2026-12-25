#include "ByteDma.hpp"
#include "InterruptGuard.hpp"
#include "SystemTick.h"
#include "HardwareI2C.hpp"
#include "stm32f1xx_ll_i2c.h"

namespace {
constexpr std::uint32_t kTimeoutMs = 4;
constexpr auto kErrors = I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR;

bool Valid(HardwareI2C::Pin p) noexcept {
  return IS_GPIO_ALL_INSTANCE(p.port) && p.mask && !(p.mask & (p.mask - 1U));
}

// F1 输出模式 CNF[1] 选择普通/复用，保留开漏位与 MX 配置的速度。
void Alternate(HardwareI2C::Pin pin, bool enable) noexcept {
  const auto index = __builtin_ctz(pin.mask);
  auto &cr = index < 8 ? pin.port->CRL : pin.port->CRH;
  const auto bit = 8U << (4 * (index % 8));
  InterruptGuard guard;
  if (enable)
    cr |= bit;
  else
    cr &= ~bit;
}
} // namespace

HardwareI2C::~HardwareI2C() {
  if (initialized_ && state_ != State::Idle) {
    InterruptGuard guard;
    StopRequests();
    ResetPeripheral();
  }
}

BspStatus HardwareI2C::Init() noexcept {
  if (initialized_)
    return BspStatus::Ok;
  if (!config_.i2c || !(config_.i2c->CR1 & I2C_CR1_PE))
    return BspStatus::NotInitialized;
  if (!ByteDma::Configured(config_.rx, 0U) || !ByteDma::Configured(config_.tx, DMA_CCR_DIR) ||
      ((delay_ || now_) &&
       (!delay_ || !now_ || !Valid(config_.scl) || !Valid(config_.sda))))
    return BspStatus::InvalidConfiguration;
  initialized_ = true;
  return BspStatus::Ok;
}

BspStatus HardwareI2C::ReadRegister(std::uint8_t address, std::uint8_t reg,
                                    std::uint8_t *data,
                                    std::uint16_t length) noexcept {
  if (__get_PRIMASK())
    return BspStatus::Busy;
  return Wait(BeginReadRegister(address, reg, data, length, kTimeoutMs));
}

BspStatus HardwareI2C::WriteRegister(std::uint8_t address, std::uint8_t reg,
                                     const std::uint8_t *data,
                                     std::uint16_t length) noexcept {
  if (__get_PRIMASK())
    return BspStatus::Busy;
  return Wait(BeginWriteRegister(address, reg, data, length, kTimeoutMs));
}

BspStatus HardwareI2C::Wait(BspStatus start) noexcept {
  if (!IsOk(start))
    return start;
  BspStatus result;
  while (!TakeResult(result)) {
    // 前台保持 IRQ 开放，TakeResult 按同一笔事务的毫秒期限中止。
  }
  return result;
}

BspStatus HardwareI2C::BeginReadRegister(std::uint8_t address, std::uint8_t reg,
                                         std::uint8_t *data,
                                         std::uint16_t length,
                                         std::uint32_t timeout_ms) noexcept {
  return Begin(address, reg, data, nullptr, length, timeout_ms);
}

BspStatus HardwareI2C::BeginWriteRegister(std::uint8_t address,
                                          std::uint8_t reg,
                                          const std::uint8_t *data,
                                          std::uint16_t length,
                                          std::uint32_t timeout_ms) noexcept {
  return Begin(address, reg, nullptr, data, length, timeout_ms);
}

BspStatus HardwareI2C::Begin(std::uint8_t address, std::uint8_t reg,
                             std::uint8_t *rx, const std::uint8_t *tx,
                             std::uint16_t length,
                             std::uint32_t timeout_ms) noexcept {
  if (!initialized_)
    return BspStatus::NotInitialized;
  if (address > 0x7f || (!rx && !tx) || !length || !timeout_ms)
    return BspStatus::InvalidArgument;
  if (state_ != State::Idle)
    return BspStatus::Busy;
  const auto status = EnsureBusIdle();
  if (!IsOk(status))
    return status;
  rx_ = rx;
  tx_ = tx;
  length_ = length;
  address_ = address << 1;
  reg_ = reg;
  started_ms_ = GetMilliseconds();
  timeout_ms_ = timeout_ms;
  auto *i2c = config_.i2c;
  InterruptGuard guard;
  state_ = State::Address;
  i2c->CR1 |= I2C_CR1_ACK;
  i2c->CR2 |= I2C_CR2_ITEVTEN | I2C_CR2_ITERREN;
  LL_I2C_GenerateStartCondition(i2c);
  return BspStatus::Ok;
}

void HardwareI2C::OnEventInterrupt() noexcept {
  auto *i2c = config_.i2c;
  const auto state = state_.load();
  if (state == State::Idle || state == State::Done)
    return;
  const auto sr = i2c->SR1;
  if (sr & kErrors) {
    OnErrorInterrupt();
    return;
  }
  if (sr & I2C_SR1_SB) {
    LL_I2C_TransmitData8(i2c, address_ | (state == State::Restart));
  } else if (sr & I2C_SR1_ADDR) {
    if (state == State::Address) {
      LL_I2C_ClearFlag_ADDR(i2c);
      LL_I2C_TransmitData8(i2c, reg_);
      state_ = State::Register;
    } else if (state == State::Restart && length_ == 1) {
      // RM0008 EV6_1：先撤 ACK，清 ADDR 后立即请求 STOP。
      InterruptGuard guard;
      i2c->CR1 &= ~I2C_CR1_ACK;
      LL_I2C_ClearFlag_ADDR(i2c);
      LL_I2C_GenerateStopCondition(i2c);
      state_ = State::Single;
      i2c->CR2 |= I2C_CR2_ITBUFEN;
    } else if (state == State::Restart) {
      // 至少两字节时 LAST 令外设在最后一个字节发 NACK。
      ByteDma::Start(config_.rx, i2c->DR, rx_, length_);
      state_ = State::Rx;
      i2c->CR2 = (i2c->CR2 & ~I2C_CR2_ITEVTEN) | I2C_CR2_DMAEN | I2C_CR2_LAST;
      LL_I2C_ClearFlag_ADDR(i2c);
    }
  } else if (state == State::Single && (sr & I2C_SR1_RXNE)) {
    *rx_ = LL_I2C_ReceiveData8(i2c);
    Finish(BspStatus::Ok);
  } else if (state == State::Register && (sr & I2C_SR1_BTF)) {
    if (rx_) {
      state_ = State::Restart;
      LL_I2C_GenerateStartCondition(i2c);
    } else {
      ByteDma::Start(config_.tx, i2c->DR, tx_, length_);
      state_ = State::Tx;
      i2c->CR2 = (i2c->CR2 & ~I2C_CR2_ITEVTEN) | I2C_CR2_DMAEN;
    }
  } else if (state == State::Drain && (sr & I2C_SR1_BTF)) {
    LL_I2C_GenerateStopCondition(i2c);
    Finish(BspStatus::Ok);
  }
}

void HardwareI2C::OnErrorInterrupt() noexcept {
  const auto state = state_.load();
  if (state == State::Idle || state == State::Done)
    return;
  auto *i2c = config_.i2c;
  const auto errors = i2c->SR1 & kErrors;
  if (!errors)
    return;
  i2c->SR1 = ~errors;
  if (!(errors & I2C_SR1_ARLO) && (i2c->SR2 & I2C_SR2_MSL))
    LL_I2C_GenerateStopCondition(i2c);
  Finish(errors == I2C_SR1_AF ? BspStatus::NoAck : BspStatus::HardwareError);
}

void HardwareI2C::OnRxDmaInterrupt() noexcept {
  if (!initialized_)
    return;
  const auto flags = config_.rx.TakeFlags();
  if (state_ != State::Rx)
    return;
  if (config_.i2c->SR1 & kErrors)
    OnErrorInterrupt();
  else if (flags & (DMA_ISR_TCIF1 | DMA_ISR_TEIF1)) {
    LL_I2C_GenerateStopCondition(config_.i2c);
    Finish(flags & DMA_ISR_TEIF1 ? BspStatus::HardwareError : BspStatus::Ok);
  }
}

void HardwareI2C::OnTxDmaInterrupt() noexcept {
  if (!initialized_)
    return;
  const auto flags = config_.tx.TakeFlags();
  if (state_ != State::Tx)
    return;
  auto *i2c = config_.i2c;
  if (i2c->SR1 & kErrors)
    OnErrorInterrupt();
  else if (flags & DMA_ISR_TEIF1) {
    LL_I2C_GenerateStopCondition(i2c);
    Finish(BspStatus::HardwareError);
  } else if (flags & DMA_ISR_TCIF1) {
    // DMA TC 只保证 DR 已写入，等 BTF 确认最后一字节和应答。
    i2c->CR2 &= ~I2C_CR2_DMAEN;
    ByteDma::Stop(config_.tx);
    state_ = State::Drain;
    i2c->CR2 |= I2C_CR2_ITEVTEN;
  }
}

void HardwareI2C::StopRequests() noexcept {
  config_.i2c->CR2 &= ~(I2C_CR2_DMAEN | I2C_CR2_LAST | I2C_CR2_ITBUFEN |
                        I2C_CR2_ITEVTEN | I2C_CR2_ITERREN);
  ByteDma::Stop(config_.rx);
  ByteDma::Stop(config_.tx);
}

void HardwareI2C::Finish(BspStatus status) noexcept {
  StopRequests();
  result_ = status;
  state_ = State::Done;
}

bool HardwareI2C::TakeResult(BspStatus &result) noexcept {
  const auto state = state_.load();
  if (state == State::Idle)
    return false;
  const bool expired = GetMilliseconds() - started_ms_ >= timeout_ms_;
  if (state != State::Done && !expired)
    return false;
  {
    InterruptGuard guard;
    if (state_ == State::Done && !IsOk(result_)) {
      result = result_;
    } else if (state_ == State::Done &&
               !LL_I2C_IsActiveFlag_BUSY(config_.i2c) &&
               !(config_.i2c->CR1 & I2C_CR1_STOP)) {
      result = BspStatus::Ok;
      state_ = State::Idle;
      return true;
    } else if (!expired) {
      return false;
    } else {
      StopRequests();
      result = BspStatus::Timeout;
    }
    state_ = State::Idle;
  }
  // NACK 或 DMA 错误可能刚请求 STOP。给硬件同预检的释放窗口，
  // 避免立即 SWRST 截断 STOP。挂死时仍能有界地退出。
  const auto start = GetMilliseconds();
  for (unsigned n = 0; n < 4096U && (config_.i2c->CR1 & I2C_CR1_STOP); ++n)
    if (GetMilliseconds() - start >= 2U)
      break;
  ResetPeripheral();
  (void)EnsureBusIdle(); // 本次错误仍交付，不自动重放写入
  return true;
}

void HardwareI2C::ResetPeripheral() noexcept {
  auto *i2c = config_.i2c;
  const auto freq = i2c->CR2, ccr = i2c->CCR, rise = i2c->TRISE,
             own = i2c->OAR1;
  LL_I2C_EnableReset(i2c);
  LL_I2C_DisableReset(i2c);
  i2c->CR2 = freq;
  i2c->CCR = ccr;
  i2c->TRISE = rise;
  i2c->OAR1 = own;
  i2c->CR1 = I2C_CR1_PE | I2C_CR1_ACK;
}

BspStatus HardwareI2C::EnsureBusIdle() noexcept {
  const auto start = GetMilliseconds();
  for (unsigned polls = 0; polls < 4096U; ++polls) {
    if (!LL_I2C_IsActiveFlag_BUSY(config_.i2c) &&
        !(config_.i2c->CR1 & I2C_CR1_STOP))
      return BspStatus::Ok;
    if (GetMilliseconds() - start >= 2U)
      break;
  }
  const auto scl = config_.scl, sda = config_.sda;
  if (!delay_ || !(scl.port->IDR & scl.mask) || (sda.port->IDR & sda.mask))
    return BspStatus::Busy;
  ++clear_attempts_;
  LL_I2C_Disable(config_.i2c);
  scl.port->BSRR = scl.mask;
  sda.port->BSRR = sda.mask;
  Alternate(scl, false);
  Alternate(sda, false);
  SoftwareI2C lines{scl.port, scl.mask, sda.port, sda.mask, delay_, now_};
  auto result = lines.Init();
  Alternate(scl, true);
  Alternate(sda, true);
  ResetPeripheral();
  delay_(5);
  if (IsOk(result) &&
      (!(scl.port->IDR & scl.mask) || !(sda.port->IDR & sda.mask) ||
       LL_I2C_IsActiveFlag_BUSY(config_.i2c)))
    result = BspStatus::Busy;
  last_clear_ = result;
  if (IsOk(result))
    ++clear_successes_;
  return result;
}
