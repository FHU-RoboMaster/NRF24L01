#include "NRF24L01.hpp"

#include "thread.hpp"
#include "timebase.hpp"

#include <cstring>

NRF24L01::NRF24L01(LibXR::HardwareContainer& hw,
                   LibXR::ApplicationManager& app)
    : NRF24L01(hw, app, Config{})
{
}

NRF24L01::NRF24L01(LibXR::HardwareContainer& hw,
                   LibXR::ApplicationManager& app, const Config& config)
    : config_(config),
      tx_topic_(LibXR::Topic::CreateTopic<TxRequest>(config.tx_topic_name)),
      rx_topic_(LibXR::Topic::CreateTopic<RxFrame>(config.rx_topic_name)),
      status_topic_(LibXR::Topic::CreateTopic<Status>(config.status_topic_name)),
      tx_subscriber_(tx_topic_),
      spi_operation_(spi_semaphore_, config.spi_timeout_ms)
{
  // 模块允许使用专用别名，也兼容工程中现有的 SPI2/片选/CE 通用别名。
  spi_ = hw.FindOrExit<LibXR::SPI>({"spi_nrf24l01", "spi2"});
  csn_ = hw.FindOrExit<LibXR::GPIO>({"nrf24l01_csn", "spi2_cs"});
  ce_ = hw.FindOrExit<LibXR::GPIO>({"nrf24l01_ce", "ce"});

  // NRF24L01 SPI 上限为 10 MHz，工作在 Mode 0，数据高位先发。
  const auto prescaler = spi_->CalcPrescaler(10000000, 0, true);
  auto err = spi_->SetConfig({LibXR::SPI::ClockPolarity::LOW,
                              LibXR::SPI::ClockPhase::EDGE_1, prescaler, false});
  if (err == LibXR::ErrorCode::OK)
  {
    err = csn_->SetConfig({LibXR::GPIO::Direction::OUTPUT_PUSH_PULL,
                           LibXR::GPIO::Pull::NONE});
  }
  if (err == LibXR::ErrorCode::OK)
  {
    err = ce_->SetConfig({LibXR::GPIO::Direction::OUTPUT_PUSH_PULL,
                          LibXR::GPIO::Pull::NONE});
  }
  // 空闲时 CSN 为高、CE 为低；先启动 Topic 等待并注册应用，再尝试初始化芯片。
  csn_->Write(true);
  ce_->Write(false);
  tx_subscriber_.StartWaiting();
  app.Register(*this);

  if (err == LibXR::ErrorCode::OK)
  {
    Initialize();
  }
  else
  {
    MarkOffline(DriverError::INIT_FAILED, err);
  }
}

LibXR::ErrorCode NRF24L01::Transfer(uint8_t command, LibXR::ConstRawData write,
                                    LibXR::RawData read, uint8_t* chip_status)
{
  // SPI 是全双工总线：事务长度取读写载荷的较大者，空余发送字节填 NOP，
  // 返回的第一个字节始终是芯片 STATUS，随后才是寄存器或载荷数据。
  const size_t payload_size = write.size_ > read.size_ ? write.size_ : read.size_;
  if (payload_size > MAX_PAYLOAD_SIZE)
  {
    return LibXR::ErrorCode::SIZE_ERR;
  }
  tx_buffer_.fill(NOP);
  rx_buffer_.fill(0);
  tx_buffer_[0] = command;
  if (write.size_ != 0)
  {
    std::memcpy(tx_buffer_.data() + 1, write.addr_, write.size_);
  }
  // CSN 的下降沿开始命令，完成整个命令+载荷后再拉高结束事务。
  csn_->Write(false);
  const auto err = spi_->ReadAndWrite({rx_buffer_.data(), payload_size + 1},
                                      {tx_buffer_.data(), payload_size + 1},
                                      spi_operation_);
  csn_->Write(true);
  if (err != LibXR::ErrorCode::OK)
  {
    return err;
  }
  if (chip_status != nullptr)
  {
    *chip_status = rx_buffer_[0];
  }
  if (read.size_ != 0)
  {
    std::memcpy(read.addr_, rx_buffer_.data() + 1, read.size_);
  }
  return LibXR::ErrorCode::OK;
}

LibXR::ErrorCode NRF24L01::ValidateConfiguration(uint8_t expected_config)
{
  // 定期回读关键配置，既检测 SPI 通信，也检测芯片意外复位或寄存器漂移。
  const uint8_t expected[][2] = {
      {CONFIG, expected_config}, {EN_AA, 0x01}, {EN_RXADDR, 0x01},
      {SETUP_AW, 0x03},
      {SETUP_RETR, BuildRetransmit()}, {RF_CH, config_.rf_channel},
      {RF_SETUP, BuildRfSetup()},
      {FEATURE, static_cast<uint8_t>(config_.payload_mode == PayloadMode::DYNAMIC ? 4 : 0)},
      {DYNPD, static_cast<uint8_t>(config_.payload_mode == PayloadMode::DYNAMIC ? 1 : 0)},
      {RX_PW_P0, static_cast<uint8_t>(config_.payload_mode == PayloadMode::FIXED_32 ? 32 : 0)}};
  for (const auto& item : expected)
  {
    uint8_t actual = 0;
    const auto err = ReadRegister(item[0], actual);
    if (err != LibXR::ErrorCode::OK) return err;
    if (actual != item[1]) return LibXR::ErrorCode::CHECK_ERR;
  }
  std::array<uint8_t, 5> rx_address{};
  std::array<uint8_t, 5> tx_address{};
  auto err = ReadRegisters(RX_ADDR_P0, {rx_address.data(), rx_address.size()});
  if (err != LibXR::ErrorCode::OK) return err;
  err = ReadRegisters(TX_ADDR, {tx_address.data(), tx_address.size()});
  if (err != LibXR::ErrorCode::OK) return err;
  // TX 模式下管道 0 临时使用发送地址以接收 ACK；RX 模式则使用常态接收地址。
  const auto& expected_rx =
      (expected_config & 0x01U) != 0U ? config_.rx_address : config_.tx_address;
  if (rx_address != expected_rx || tx_address != config_.tx_address)
  {
    return LibXR::ErrorCode::CHECK_ERR;
  }
  return LibXR::ErrorCode::OK;
}

bool NRF24L01::ConfigurePayloadMode()
{
  const uint8_t feature = config_.payload_mode == PayloadMode::DYNAMIC ? 0x04 : 0;
  const uint8_t dynpd = config_.payload_mode == PayloadMode::DYNAMIC ? 0x01 : 0;
  uint8_t readback = 0;
  if (WriteRegister(FEATURE, feature) != LibXR::ErrorCode::OK ||
      ReadRegister(FEATURE, readback) != LibXR::ErrorCode::OK)
  {
    return false;
  }
  // 某些兼容芯片上电后 FEATURE 被锁定，需要 ACTIVATE 0x73 才允许写入。
  // 仅动态载荷确实未生效时执行该兼容流程，避免无意义地切换特性锁。
  if (readback != feature && config_.payload_mode == PayloadMode::DYNAMIC)
  {
    const uint8_t magic = 0x73;
    if (Transfer(ACTIVATE, {&magic, 1}, {}) != LibXR::ErrorCode::OK ||
        WriteRegister(FEATURE, feature) != LibXR::ErrorCode::OK ||
        ReadRegister(FEATURE, readback) != LibXR::ErrorCode::OK)
    {
      return false;
    }
  }
  return readback == feature && WriteRegister(DYNPD, dynpd) == LibXR::ErrorCode::OK &&
         WriteRegister(RX_PW_P0, config_.payload_mode == PayloadMode::FIXED_32
                                     ? MAX_PAYLOAD_SIZE
                                     : 0) == LibXR::ErrorCode::OK;
}

bool NRF24L01::EnterRx()
{
  // 先拉低 CE 修改 CONFIG，再等待芯片从待机进入 RX 的稳定时间后拉高 CE。
  ce_->Write(false);
  if (WriteRegister(CONFIG, CONFIG_BASE | 0x03) != LibXR::ErrorCode::OK)
  {
    return false;
  }
  LibXR::Timebase::DelayMicroseconds(1500);
  ce_->Write(true);
  return true;
}

bool NRF24L01::EnterTx()
{
  // PTX 模式下 CE 高脉冲必须至少保持 10 us；这里使用 15 us 留出裕量。
  ce_->Write(false);
  if (WriteRegister(CONFIG, CONFIG_BASE | 0x02) != LibXR::ErrorCode::OK)
  {
    return false;
  }
  ce_->Write(true);
  LibXR::Timebase::DelayMicroseconds(15);
  ce_->Write(false);
  return true;
}

bool NRF24L01::Initialize()
{
  // 初始化期间始终保持 CE 低，并在全部寄存器、FIFO 和回读验证通过前保持离线。
  online_ = false;
  ce_->Write(false);
  const uint8_t values[][2] = {{CONFIG, CONFIG_BASE}, {EN_AA, 0x01},
                               {EN_RXADDR, 0x01},    {SETUP_AW, 0x03},
                               {SETUP_RETR, BuildRetransmit()},
                               {RF_CH, config_.rf_channel},
                               {RF_SETUP, BuildRfSetup()}};
  for (const auto& value : values)
  {
    if (WriteRegister(value[0], value[1]) != LibXR::ErrorCode::OK)
    {
      MarkOffline(DriverError::INIT_FAILED, LibXR::ErrorCode::FAILED);
      return false;
    }
  }
  // 配置载荷、双向地址，清空上次会话遗留 FIFO/中断标志，最后进入 RX 并回读验证。
  if (!ConfigurePayloadMode() ||
      WriteRegisters(RX_ADDR_P0, {config_.rx_address.data(), 5}) !=
          LibXR::ErrorCode::OK ||
      WriteRegisters(TX_ADDR, {config_.tx_address.data(), 5}) !=
          LibXR::ErrorCode::OK ||
      CommandOnly(FLUSH_TX) != LibXR::ErrorCode::OK ||
      CommandOnly(FLUSH_RX) != LibXR::ErrorCode::OK ||
      WriteRegister(STATUS, 0x70) != LibXR::ErrorCode::OK || !EnterRx() ||
      ValidateConfiguration() != LibXR::ErrorCode::OK)
  {
    MarkOffline(DriverError::INIT_FAILED, LibXR::ErrorCode::FAILED);
    return false;
  }
  // 只有完整初始化成功才恢复在线状态并清零连续错误计数。
  online_ = true;
  last_error_ = DriverError::NONE;
  consecutive_errors_ = 0;
  last_heartbeat_ms_ = LibXR::Thread::GetTime();
  last_health_check_ms_ = last_heartbeat_ms_;
  PublishStatus(Event::INITIALIZED);
  return true;
}

bool NRF24L01::ValidStatus(uint8_t status) const
{
  // MISO 浮空常表现为 0xFF；TX_DS 与 MAX_RT 同时置位也不应作为有效发送结果。
  return status != 0xFF && (status & (STATUS_MAX_RT | STATUS_TX_DS)) !=
                               (STATUS_MAX_RT | STATUS_TX_DS);
}

void NRF24L01::MarkOffline(DriverError error, LibXR::ErrorCode libxr_error,
                           uint8_t chip_status)
{
  // 硬件级错误统一关闭 CE 并记录恢复计时起点，OnMonitor() 将负责后续重试。
  online_ = false;
  ce_->Write(false);
  last_error_ = error;
  consecutive_errors_++;
  last_recovery_ms_ = LibXR::Thread::GetTime();
  PublishStatus(Event::INITIALIZATION_FAILED, error, libxr_error, chip_status);
}

void NRF24L01::MarkTxOffline(const TxRequest& request, DriverError error,
                             LibXR::ErrorCode libxr_error, uint8_t chip_status)
{
  // 与普通离线不同，发送路径还要累计失败并保留 request_id 供调用方关联结果。
  online_ = false;
  ce_->Write(false);
  last_error_ = error;
  consecutive_errors_++;
  tx_failed_++;
  last_recovery_ms_ = LibXR::Thread::GetTime();
  PublishStatus(Event::TX_FAILED, error, libxr_error, chip_status,
                request.request_id);
}

void NRF24L01::PublishStatus(Event event, DriverError error,
                             LibXR::ErrorCode libxr_error, uint8_t chip_status,
                             uint32_t request_id)
{
  // 每次发布都复制当前累计量，订阅者得到的是发布瞬间的一致状态快照。
  Status status;
  status.event = event;
  status.error = error;
  status.libxr_error = libxr_error;
  status.chip_status = chip_status;
  status.request_id = request_id;
  status.online = online_;
  status.consecutive_errors = consecutive_errors_;
  status.tx_success = tx_success_;
  status.tx_failed = tx_failed_;
  status.rx_count = rx_count_;
  status.sequence = status_sequence_++;
  status_topic_.Publish(status);
}

bool NRF24L01::PollReceive()
{
  // 先用 NOP 取得 STATUS，再检查 FIFO_STATUS，兼容 RX_DR 已清但 FIFO 仍有数据的情况。
  uint8_t status = 0;
  const auto err = Transfer(NOP, {}, {}, &status);
  if (err != LibXR::ErrorCode::OK)
  {
    MarkOffline(DriverError::SPI, err);
    return false;
  }
  if (!ValidStatus(status))
  {
    MarkOffline(DriverError::INVALID_DEVICE_STATUS, LibXR::ErrorCode::STATE_ERR,
                status);
    return false;
  }
  uint8_t fifo_status = FIFO_RX_EMPTY;
  const auto fifo_err = ReadRegister(FIFO_STATUS, fifo_status);
  if (fifo_err != LibXR::ErrorCode::OK)
  {
    MarkOffline(DriverError::SPI, fifo_err, status);
    return false;
  }
  if ((status & STATUS_RX_DR) == 0 && (fifo_status & FIFO_RX_EMPTY) != 0) return true;

  // 固定载荷模式不读取宽度，直接按 32 byte 处理；动态模式由芯片报告实际长度。
  uint8_t length = MAX_PAYLOAD_SIZE;
  if (config_.payload_mode == PayloadMode::DYNAMIC &&
      Transfer(R_RX_PL_WID, {}, {&length, 1}) != LibXR::ErrorCode::OK)
  {
    MarkOffline(DriverError::SPI, LibXR::ErrorCode::FAILED, status);
    return false;
  }
  if (length == 0 || length > MAX_PAYLOAD_SIZE)
  {
    // 非法动态宽度意味着 RX FIFO 内容不可可信，必须清空 FIFO 并清除 RX_DR。
    const auto flush_err = CommandOnly(FLUSH_RX);
    const auto clear_err = WriteRegister(STATUS, STATUS_RX_DR);
    if (flush_err != LibXR::ErrorCode::OK || clear_err != LibXR::ErrorCode::OK)
    {
      MarkOffline(DriverError::SPI,
                  flush_err != LibXR::ErrorCode::OK ? flush_err : clear_err,
                  status);
      return false;
    }
    last_error_ = DriverError::INVALID_RX_WIDTH;
    consecutive_errors_++;
    PublishStatus(Event::RX_REJECTED, last_error_, LibXR::ErrorCode::SIZE_ERR,
                  status);
    return false;
  }
  // 仅成功取出载荷并清除中断标志后才计数和发布，避免重复消费同一帧。
  RxFrame frame;
  frame.sequence = rx_sequence_++;
  frame.length = length;
  if (Transfer(R_RX_PAYLOAD, {}, {frame.data.data(), length}) !=
      LibXR::ErrorCode::OK)
  {
    MarkOffline(DriverError::SPI, LibXR::ErrorCode::FAILED, status);
    return false;
  }
  const auto clear_err = WriteRegister(STATUS, STATUS_RX_DR);
  if (clear_err != LibXR::ErrorCode::OK)
  {
    MarkOffline(DriverError::SPI, clear_err, status);
    return false;
  }
  rx_count_++;
  last_error_ = DriverError::NONE;
  consecutive_errors_ = 0;
  rx_topic_.Publish(frame);
  PublishStatus(Event::RX_RECEIVED);
  return true;
}

void NRF24L01::Send(const TxRequest& request)
{
  // 0 byte 和超过芯片上限的请求属于调用方错误，不影响芯片在线状态。
  if (request.length == 0 || request.length > MAX_PAYLOAD_SIZE)
  {
    last_error_ = DriverError::INVALID_TX_LENGTH;
    tx_failed_++;
    consecutive_errors_++;
    PublishStatus(Event::TX_REJECTED, last_error_, LibXR::ErrorCode::SIZE_ERR, 0,
                  request.request_id);
    return;
  }
  // 发送前先退出 PRX 接收状态。地址、CONFIG 和 TX FIFO 都在 standby 下更新，
  // 最后再由 EnterTx() 产生 CE 脉冲启动真正发射。
  ce_->Write(false);
  // 固定模式先清零整个缓冲区并发送 32 byte，短请求的尾部因此自动补零；
  // 动态模式只发送 request.length 指定的有效数据。
  std::array<uint8_t, MAX_PAYLOAD_SIZE> payload{};
  std::memcpy(payload.data(), request.data.data(), request.length);
  const size_t length = config_.payload_mode == PayloadMode::FIXED_32
                            ? MAX_PAYLOAD_SIZE
                            : request.length;
  // 清除旧结果、将管道 0 暂时切到发送地址以接收自动应答，
  // 写入 TX FIFO 后切到 PTX 并产生 CE 脉冲启动发送。
  if (WriteRegister(STATUS, STATUS_MAX_RT | STATUS_TX_DS) != LibXR::ErrorCode::OK ||
      WriteRegisters(TX_ADDR, {config_.tx_address.data(), 5}) !=
          LibXR::ErrorCode::OK ||
      WriteRegisters(RX_ADDR_P0, {config_.tx_address.data(), 5}) !=
          LibXR::ErrorCode::OK ||
      Transfer(W_TX_PAYLOAD, {payload.data(), length}, {}) != LibXR::ErrorCode::OK ||
      !EnterTx())
  {
    MarkTxOffline(request, DriverError::SPI, LibXR::ErrorCode::FAILED);
    return;
  }

  // 在有效超时预算内让出线程并轮询 TX_DS/MAX_RT；SPI 或状态异常会立即离线。
  uint8_t status = 0;
  const uint32_t start = LibXR::Thread::GetTime();
  DriverError result = DriverError::TX_TIMEOUT;
  while (static_cast<uint32_t>(LibXR::Thread::GetTime() - start) <
         EffectiveTxTimeoutMs())
  {
    const auto err = Transfer(NOP, {}, {}, &status);
    if (err != LibXR::ErrorCode::OK)
    {
      MarkTxOffline(request, DriverError::SPI, err, status);
      return;
    }
    if (!ValidStatus(status))
    {
      MarkTxOffline(request, DriverError::INVALID_DEVICE_STATUS,
                    LibXR::ErrorCode::STATE_ERR, status);
      return;
    }
    if ((status & STATUS_TX_DS) != 0)
    {
      result = DriverError::NONE;
      break;
    }
    if ((status & STATUS_MAX_RT) != 0)
    {
      result = DriverError::MAX_RETRIES;
      break;
    }
    LibXR::Thread::Yield();
  }

  if (result == DriverError::TX_TIMEOUT)
  {
    // 纯超时可能源于对端无响应，也可能是本机配置丢失；先回读 PTX 配置，
    // 配置不一致按硬件错误离线，配置正常才保留为可恢复的单次发送超时。
    const auto validation = ValidateConfiguration(CONFIG_BASE | 0x02);
    if (validation != LibXR::ErrorCode::OK)
    {
      MarkTxOffline(request,
                    validation == LibXR::ErrorCode::CHECK_ERR
                        ? DriverError::INVALID_DEVICE_STATUS
                        : DriverError::SPI,
                    validation, status);
      return;
    }
  }

  // 无论成功或失败都清除发送标志；失败时额外丢弃 TX FIFO 中未发出的载荷。
  // 随后恢复常态 RX 地址并重新进入接收模式。
  auto cleanup_err = WriteRegister(STATUS, STATUS_MAX_RT | STATUS_TX_DS);
  if (cleanup_err == LibXR::ErrorCode::OK && result != DriverError::NONE)
  {
    cleanup_err = CommandOnly(FLUSH_TX);
  }
  if (cleanup_err == LibXR::ErrorCode::OK)
  {
    cleanup_err =
        WriteRegisters(RX_ADDR_P0, {config_.rx_address.data(), 5});
  }
  if (cleanup_err != LibXR::ErrorCode::OK || !EnterRx())
  {
    MarkTxOffline(request, DriverError::SPI,
                  cleanup_err != LibXR::ErrorCode::OK
                      ? cleanup_err
                      : LibXR::ErrorCode::FAILED,
                  status);
    return;
  }
  last_error_ = result;
  if (result == DriverError::NONE)
  {
    tx_success_++;
    consecutive_errors_ = 0;
    PublishStatus(Event::TX_SUCCEEDED, result, LibXR::ErrorCode::OK, status,
                  request.request_id);
  }
  else
  {
    tx_failed_++;
    consecutive_errors_++;
    PublishStatus(Event::TX_FAILED, result,
                  result == DriverError::TX_TIMEOUT ? LibXR::ErrorCode::TIMEOUT
                                                    : LibXR::ErrorCode::NO_RESPONSE,
                  status, request.request_id);
  }
}

bool NRF24L01::ProcessTxRequest()
{
  if (!tx_subscriber_.Available()) return false;
  // ASyncSubscriber 是单槽等待模型：取得当前请求后立即重新挂起下一次等待。
  const TxRequest request = tx_subscriber_.GetData();
  tx_subscriber_.StartWaiting();
  if (!online_)
  {
    // 离线期间仍消费请求并明确发布 NOT_READY，避免调用方无限等待结果。
    tx_failed_++;
    last_error_ = DriverError::NOT_READY;
    consecutive_errors_++;
    PublishStatus(Event::NOT_READY, last_error_, LibXR::ErrorCode::STATE_ERR, 0,
                  request.request_id);
    return true;
  }
  Send(request);
  return true;
}

void NRF24L01::OnMonitor()
{
  const uint32_t now = LibXR::Thread::GetTime();
  if (!online_)
  {
    // 离线时优先回应已经到达的发送请求；空闲轮次才按恢复周期重新初始化。
    if (ProcessTxRequest()) return;
    if (static_cast<uint32_t>(now - last_recovery_ms_) >=
        config_.recovery_period_ms)
    {
      last_recovery_ms_ = now;
      Initialize();
    }
    return;
  }
  // 在线轮次按“接收一帧 -> 发送一个请求 -> 后台健康任务”的优先级执行，
  // 从而限制单轮工作量，避免长时间占用 ApplicationManager 主循环。
  if (!PollReceive()) return;
  if (ProcessTxRequest()) return;
  const uint32_t health_period =
      config_.health_check_period_ms == 0 ? 1000 : config_.health_check_period_ms;
  if (static_cast<uint32_t>(now - last_health_check_ms_) >= health_period)
  {
    // 健康检查通过回读配置发现芯片意外复位；失败后统一进入离线恢复路径。
    const auto validation = ValidateConfiguration();
    if (validation != LibXR::ErrorCode::OK)
    {
      MarkOffline(validation == LibXR::ErrorCode::CHECK_ERR
                      ? DriverError::INVALID_DEVICE_STATUS
                      : DriverError::SPI,
                  validation);
      return;
    }
    last_health_check_ms_ = now;
  }
  if (config_.heartbeat_period_ms != 0 &&
      static_cast<uint32_t>(now - last_heartbeat_ms_) >=
          config_.heartbeat_period_ms)
  {
    // 心跳只发布当前状态快照，不执行额外硬件事务。
    last_heartbeat_ms_ = now;
    PublishStatus(Event::HEARTBEAT);
  }
}
