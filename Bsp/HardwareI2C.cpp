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
                             std::uint16_t length) const noexcept {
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
  // F1 HAL 可在 STOP 尚未发完时返回。连续访问寄存器时，等上一笔释放总线。
  // 不用单个 tick 边界判超时，否则恰好跨毫秒的正常 STOP 仍可能被误判。
  const auto start = HAL_GetTick();
  for (unsigned polls = 0; polls < 4096U; ++polls) {
    if (__HAL_I2C_GET_FLAG(&handle_, I2C_FLAG_BUSY) == RESET)
      return BspStatus::Ok;
    if (HAL_GetTick() - start >= 2U)
      break;
  }
  return BspStatus::Busy;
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
    std::uint8_t *data, std::uint16_t length, std::uint32_t timeout_ms) noexcept {
  return Begin(Event::Rx, address, reg, data, length, timeout_ms);
}

BspStatus HardwareI2C::BeginWriteRegister(std::uint8_t address, std::uint8_t reg,
    const std::uint8_t *data, std::uint16_t length, std::uint32_t timeout_ms) noexcept {
  // HAL 签名不带 const，TX 只读源缓冲区。
  return Begin(Event::Tx, address, reg, const_cast<std::uint8_t *>(data),
               length, timeout_ms);
}

BspStatus HardwareI2C::Begin(Event direction, std::uint8_t address,
    std::uint8_t reg, std::uint8_t *data, std::uint16_t length,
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

  started_ms_ = HAL_GetTick();
  timeout_ms_ = timeout_ms;
  const bool read = direction == Event::Rx;
  {
    InterruptGuard guard;
    state_ = read ? State::Reading : State::Writing;
  }
  // 回调可能先于启动函数返回，成功时不再写 state_。
  const auto start = read ? HAL_I2C_Mem_Read_DMA : HAL_I2C_Mem_Write_DMA;
  const auto status = start(&handle_, address << 1, reg, I2C_MEMADD_SIZE_8BIT,
                            data, length);
  if (status == HAL_OK)
    return BspStatus::Ok;
  hal_error_ = HAL_I2C_GetError(&handle_);
  return Recover(status == HAL_BUSY ? BspStatus::Timeout
                                    : TransferStatus(handle_, status));
}

void HardwareI2C::OnInterrupt(I2C_HandleTypeDef *handle, Event event) noexcept {
  auto *bus = owner_;
  if (!bus || &bus->handle_ != handle)
    return;
  const auto state = bus->state_;
  if ((state != State::Reading && state != State::Writing) ||
      (event == Event::Rx && state != State::Reading) ||
      (event == Event::Tx && state != State::Writing))
    return;
  bus->hal_error_ = HAL_I2C_GetError(handle);
  bus->result_ = TransferStatus(*handle, event == Event::Error || bus->hal_error_
                                            ? HAL_ERROR : HAL_OK);
  bus->state_ = State::Done;
  __SEV();
}

bool HardwareI2C::TakeResult(BspStatus &result) noexcept {
  const auto now = HAL_GetTick();
  {
    InterruptGuard guard;
    if (state_ == State::Done) {
      result = result_;
      if (IsOk(result) && handle_.State == HAL_I2C_STATE_READY) {
        state_ = State::Idle;
        return true;
      }
      if (IsOk(result))
        result = BspStatus::HardwareError;
    } else {
      if ((state_ != State::Reading && state_ != State::Writing) ||
          now - started_ms_ < timeout_ms_)
        return false;
      result = BspStatus::Timeout;
      hal_error_ = HAL_I2C_GetError(&handle_);
    }
    state_ = State::Recovering;
  }
  result = Recover(result);
  return true;
}

BspStatus HardwareI2C::Recover(BspStatus reason) noexcept {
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
  const bool ready = HAL_I2C_DeInit(&handle_) == HAL_OK &&
                     HAL_I2C_Init(&handle_) == HAL_OK && DmaLinked() &&
                     handle_.State == HAL_I2C_STATE_READY &&
                     handle_.hdmarx->State == HAL_DMA_STATE_READY &&
                     handle_.hdmatx->State == HAL_DMA_STATE_READY;
  InterruptGuard guard;
  state_ = ready ? State::Idle : State::Fault;
  return ready ? reason : BspStatus::HardwareError;
}

extern "C" void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *handle) {
  HardwareI2C::OnInterrupt(handle, HardwareI2C::Event::Rx);
}
extern "C" void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *handle) {
  HardwareI2C::OnInterrupt(handle, HardwareI2C::Event::Tx);
}
extern "C" void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *handle) {
  HardwareI2C::OnInterrupt(handle, HardwareI2C::Event::Error);
}
