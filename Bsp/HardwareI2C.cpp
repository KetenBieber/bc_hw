/**
 * @file HardwareI2C.cpp
 * @author Keten (2863861004@qq.com)
 * @brief 硬件I2C接口
 * @version 0.1
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 *
 */
#include "HardwareI2C.hpp"
#include "HalStatus.hpp"
#include "main.h"
#include <initializer_list>

namespace {
// 前台用短临界区与同抢占优先级的 DMA/EV/ER ISR 交接状态。
struct InterruptGuard {
  const std::uint32_t mask = __get_PRIMASK();
  InterruptGuard() { __disable_irq(); }
  ~InterruptGuard() { __set_PRIMASK(mask); }
};

constexpr std::uint32_t kTimeoutMs = 4;

BspStatus TransferStatus(I2C_HandleTypeDef &handle,
                         HAL_StatusTypeDef status) noexcept {
  // HAL_BUSY 可能发生在 HAL 清除上次 ErrorCode 之前。
  if (status != HAL_ERROR)
    return FromHalStatus(status);
  const auto error = HAL_I2C_GetError(&handle);
  if (error & HAL_I2C_ERROR_TIMEOUT)
    return BspStatus::Timeout;
  if (error == HAL_I2C_ERROR_AF)
    return BspStatus::NoAck;
  return BspStatus::HardwareError;
}
} // namespace

HardwareI2C::~HardwareI2C() {
  InterruptGuard guard;
  if (IsInitialized())
    owner_ = nullptr;
}

BspStatus HardwareI2C::Init() noexcept {
  if (IsInitialized()) {
    InterruptGuard guard;
    return state_ == State::Fault ? BspStatus::HardwareError : BspStatus::Ok;
  }
  if (!handle_.Instance || handle_.State == HAL_I2C_STATE_RESET)
    return BspStatus::NotInitialized;
  if (handle_.Instance != I2C1 ||
      handle_.Init.AddressingMode != I2C_ADDRESSINGMODE_7BIT)
    return BspStatus::InvalidConfiguration;
  if (owner_)
    return BspStatus::ResourceConflict;
  if (!DmaLinked())
    return BspStatus::InvalidConfiguration;
  if (handle_.State != HAL_I2C_STATE_READY)
    return BspStatus::Busy;
  InterruptGuard guard;
  owner_ = this;
  return BspStatus::Ok;
}

BspStatus HardwareI2C::Check(std::uint8_t address, const void *data,
                             std::uint16_t length) noexcept {
  if (!IsInitialized())
    return BspStatus::NotInitialized;
  if (address > 0x7f || !data || !length)
    return BspStatus::InvalidArgument;
  {
    InterruptGuard guard;
    if (state_ == State::Fault)
      return BspStatus::HardwareError;
    if (state_ != State::Idle || handle_.State != HAL_I2C_STATE_READY)
      return BspStatus::Busy;
  }
  return EnsureBusIdle();
}

BspStatus HardwareI2C::EnsureBusIdle() noexcept {
  // F1 HAL 可在 STOP 尚未发完时返回。连续访问寄存器时，等上一笔释放总线。
  // 不用单个 tick 边界判超时，否则恰好跨毫秒的正常 STOP 仍可能被误判。
  const auto start = HAL_GetTick();
  for (unsigned polls = 0; polls < 4096U; ++polls) {
    if (__HAL_I2C_GET_FLAG(&handle_, I2C_FLAG_BUSY) == RESET)
      return BspStatus::Ok;
    if (HAL_GetTick() - start >= 2U)
      break;
  }
  // 只处理单主机、空闲 DMA 的卡线。禁止在正常传输或 SCL 被拉低时发脉冲。
  if (!delay_ || !now_ || !DmaLinked() ||
      handle_.hdmarx->State != HAL_DMA_STATE_READY ||
      handle_.hdmatx->State != HAL_DMA_STATE_READY ||
      !(AFIO->MAPR & AFIO_MAPR_I2C1_REMAP) ||
      (GPIOB->IDR & (GPIO_PIN_8 | GPIO_PIN_9)) != GPIO_PIN_8)
    return BspStatus::Busy;
  ++clear_attempts_;
  const auto result = Reinitialize(true);
  last_clear_ = result;
  if (IsOk(result))
    ++clear_successes_;
  return result;
}

BspStatus HardwareI2C::ReadRegister(std::uint8_t address, std::uint8_t reg,
                                    std::uint8_t *data,
                                    std::uint16_t length) noexcept {
  const auto status = Check(address, data, length);
  if (!IsOk(status))
    return status;
  return TransferStatus(handle_, HAL_I2C_Mem_Read(&handle_, address << 1, reg,
                                                  I2C_MEMADD_SIZE_8BIT, data,
                                                  length, kTimeoutMs));
}

BspStatus HardwareI2C::WriteRegister(std::uint8_t address, std::uint8_t reg,
                                     const std::uint8_t *data,
                                     std::uint16_t length) noexcept {
  const auto status = Check(address, data, length);
  if (!IsOk(status))
    return status;
  // F1 HAL 的发送接口不带 const，阻塞写只读取调用方数据。
  return TransferStatus(
      handle_,
      HAL_I2C_Mem_Write(&handle_, address << 1, reg, I2C_MEMADD_SIZE_8BIT,
                        const_cast<std::uint8_t *>(data), length, kTimeoutMs));
}

bool HardwareI2C::DmaLinked() const noexcept {
  const auto *rx = handle_.hdmarx;
  const auto *tx = handle_.hdmatx;
  return rx && tx && rx->Parent == &handle_ && tx->Parent == &handle_ &&
         rx->Instance == DMA1_Channel7 && tx->Instance == DMA1_Channel6;
}

BspStatus HardwareI2C::BeginReadRegister(std::uint8_t address, std::uint8_t reg,
                                         std::uint8_t *data,
                                         std::uint16_t length,
                                         std::uint32_t timeout_ms) noexcept {
  return Begin(Event::Rx, address, reg, data, length, timeout_ms);
}

BspStatus HardwareI2C::BeginWriteRegister(std::uint8_t address,
                                          std::uint8_t reg,
                                          const std::uint8_t *data,
                                          std::uint16_t length,
                                          std::uint32_t timeout_ms) noexcept {
  // HAL 签名不带 const，TX 只读源缓冲区。
  return Begin(Event::Tx, address, reg, const_cast<std::uint8_t *>(data),
               length, timeout_ms);
}

BspStatus HardwareI2C::Begin(Event direction, std::uint8_t address,
                             std::uint8_t reg, std::uint8_t *data,
                             std::uint16_t length,
                             std::uint32_t timeout_ms) noexcept {
  const auto check = Check(address, data, length);
  if (!IsOk(check))
    return check;
  if (!timeout_ms)
    return BspStatus::InvalidArgument;
  if (!DmaLinked())
    return BspStatus::InvalidConfiguration;
  if (handle_.hdmarx->State != HAL_DMA_STATE_READY ||
      handle_.hdmatx->State != HAL_DMA_STATE_READY)
    return BspStatus::Busy;

  // F1 等待总线到限时以 |= 追加超时位，锁忙时不改 ErrorCode。
  // 此处独占且空闲，清除旧超时位，使 HAL_BUSY 只按本次证据分类。
  handle_.ErrorCode &= ~HAL_I2C_ERROR_TIMEOUT;
  started_ms_ = HAL_GetTick();
  timeout_ms_ = timeout_ms;
  const bool read = direction == Event::Rx;
  HAL_StatusTypeDef status;
  if (read) {
    // HAL 借用发送缓冲区直到 BTF，不能传局部变量 reg 的地址。
    register_address_ = reg;
    device_address_ = address << 1;
    read_data_ = data;
    read_length_ = length;
    state_.store(State::SendingRegister, std::memory_order_release);
    status = HAL_I2C_Master_Seq_Transmit_IT(
        &handle_, device_address_, &register_address_, 1, I2C_FIRST_FRAME);
  } else {
    state_.store(State::Writing, std::memory_order_release);
    status = HAL_I2C_Mem_Write_DMA(&handle_, address << 1, reg,
                                   I2C_MEMADD_SIZE_8BIT, data, length);
  }
  // 回调可能先于启动函数返回，成功时不再写 state_。
  if (status == HAL_OK)
    return BspStatus::Ok;
  hal_error_ = HAL_I2C_GetError(&handle_);
  if (status == HAL_BUSY && (hal_error_ & HAL_I2C_ERROR_TIMEOUT))
    return Recover(BspStatus::Timeout);
  return Recover(TransferStatus(handle_, status));
}

void HardwareI2C::OnInterrupt(I2C_HandleTypeDef *handle, Event event) noexcept {
  auto *bus = owner_;
  if (!bus || &bus->handle_ != handle)
    return;
  const auto state = bus->state_.load(std::memory_order_acquire);
  if (event == Event::RegisterSent) {
    if (state != State::SendingRegister)
      return;
    // FIRST_FRAME 不发送 STOP。若 STOP 异常挂起，禁止进入 HAL 的 BUSY 等待。
    if (handle->Instance->CR1 & I2C_CR1_STOP) {
      bus->result_ = BspStatus::HardwareError;
    } else {
      bus->state_.store(State::Reading, std::memory_order_release);
      // F1 短读使用 IT 处理 ACK/POS/STOP，其余帧由 DMA 接收。
      const auto receive = bus->read_length_ <= 2 ? HAL_I2C_Master_Seq_Receive_IT
                                                 : HAL_I2C_Master_Seq_Receive_DMA;
      const auto status = receive(handle, bus->device_address_, bus->read_data_,
                                  bus->read_length_, I2C_LAST_FRAME);
      if (status == HAL_OK)
        return;
      bus->result_ = TransferStatus(*handle, status);
    }
  } else if ((event == Event::Rx && state == State::Reading) ||
             (event == Event::Tx && state == State::Writing) ||
             (event == Event::Error && (state == State::SendingRegister ||
                                       state == State::Reading ||
                                       state == State::Writing))) {
    bus->result_ = TransferStatus(
        *handle, event == Event::Error || HAL_I2C_GetError(handle) ? HAL_ERROR : HAL_OK);
  } else {
    return;
  }
  bus->hal_error_ = HAL_I2C_GetError(handle);
  bus->state_.store(State::Done, std::memory_order_release);
}

bool HardwareI2C::TakeResult(BspStatus &result) noexcept {
  const auto state = state_.load(std::memory_order_acquire);
  if (state == State::Idle || state == State::Fault || state == State::Recovering)
    return false;
  const auto now = HAL_GetTick();
  if (state != State::Done && now - started_ms_ < timeout_ms_)
    return false;
  {
    // 快照后可能已完成。到限与回调竞争时，优先交付已释放总线的结果。
    InterruptGuard guard;
    if (state_.load(std::memory_order_acquire) == State::Done) {
      if (!IsOk(result_)) {
        result = result_;
      } else if (handle_.State != HAL_I2C_STATE_READY) {
        result = BspStatus::HardwareError;
      } else {
        // HAL posts completion immediately after requesting STOP. A full
        // DMA buffer can still contain repeated DR reads with BUSY stuck.
        if (__HAL_I2C_GET_FLAG(&handle_, I2C_FLAG_BUSY) == RESET) {
          result = BspStatus::Ok;
          state_ = State::Idle;
          return true;
        }
        if (now - started_ms_ < timeout_ms_)
          return false;
        result = BspStatus::Timeout;
      }
    } else {
      result = BspStatus::Timeout;
      hal_error_ = HAL_I2C_GetError(&handle_);
    }
    state_ = State::Recovering;
  }
  result = Recover(result);
  return true;
}

BspStatus HardwareI2C::ClearLines() noexcept {
  // HAL MSP 已释放 I2C1 引脚。先预置高电平，再切开漏，避免主动拉低。
  GPIO_InitTypeDef pins{};
  pins.Pin = GPIO_PIN_8 | GPIO_PIN_9;
  pins.Mode = GPIO_MODE_OUTPUT_OD;
  pins.Pull = GPIO_NOPULL;
  pins.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIOB->BSRR = pins.Pin;
  HAL_GPIO_Init(GPIOB, &pins);
  SoftwareI2C lines{GPIOB, GPIO_PIN_8, GPIOB, GPIO_PIN_9, delay_, now_};
  return lines.Init(); // 复用最多 9 个 SCL 脉冲、时钟拉伸检查和 STOP
}

BspStatus HardwareI2C::Recover(BspStatus reason) noexcept {
  if (!IsOk(Reinitialize(false)))
    return BspStatus::HardwareError;
  // 卡线时可能没有下一次 DRDY。前台在这里完成一次检查，清线结果
  // 单独记录，不能把失败的事务改报成功，也不能重放写入。
  if (delay_ && now_)
    (void)EnsureBusIdle();
  return reason;
}

BspStatus HardwareI2C::Reinitialize(bool clear_lines) noexcept {
  // F1 前缀失败可能遗留 Lock，DMA TE 可能仍使能请求。先隔离中断和
  // 两个独占通道，再由 MSP DeInit 清标志并重建链接，不依赖异步 abort。
  {
    InterruptGuard guard;
    state_ = State::Recovering;
    __HAL_I2C_DISABLE_IT(&handle_, I2C_IT_EVT | I2C_IT_ERR | I2C_IT_BUF);
    for (auto *dma : {handle_.hdmarx, handle_.hdmatx}) {
      __HAL_DMA_DISABLE_IT(dma, DMA_IT_TC | DMA_IT_HT | DMA_IT_TE);
      __HAL_DMA_DISABLE(dma);
    }
  }
  const bool released = HAL_I2C_DeInit(&handle_) == HAL_OK;
  auto result = released && clear_lines ? ClearLines() : BspStatus::Ok;
  // 清线失败也必须交还引脚，恢复 CubeMX 的复用开漏、DMA 和 NVIC。
  const bool ready = released && HAL_I2C_Init(&handle_) == HAL_OK &&
                     DmaLinked() && handle_.State == HAL_I2C_STATE_READY &&
                     handle_.hdmarx->State == HAL_DMA_STATE_READY &&
                     handle_.hdmatx->State == HAL_DMA_STATE_READY;
  if (ready && clear_lines && IsOk(result)) {
    delay_(5U); // 复用开漏恢复后留出总线空闲时间，再检查线电平和 BUSY。
    constexpr auto pins = GPIO_PIN_8 | GPIO_PIN_9;
    if ((GPIOB->IDR & pins) != pins ||
        __HAL_I2C_GET_FLAG(&handle_, I2C_FLAG_BUSY) != RESET)
      result = BspStatus::Busy;
  }
  InterruptGuard guard;
  state_ = ready ? State::Idle : State::Fault;
  return ready ? result : BspStatus::HardwareError;
}

extern "C" void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *handle) {
  HardwareI2C::OnInterrupt(handle, HardwareI2C::Event::RegisterSent);
}
extern "C" void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *handle) {
  HardwareI2C::OnInterrupt(handle, HardwareI2C::Event::Rx);
}
extern "C" void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *handle) {
  HardwareI2C::OnInterrupt(handle, HardwareI2C::Event::Tx);
}
extern "C" void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *handle) {
  HardwareI2C::OnInterrupt(handle, HardwareI2C::Event::Error);
}
