#pragma once
// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: Thread-owned NRF24L01 transceiver with LibXR Topic transport
constructor_args:
  - tx_address: [0x11, 0x22, 0x33, 0x44, 0x55]
  - rx_address: [0x11, 0x22, 0x33, 0x44, 0x55]
  - rf_channel: 2
  - data_rate: NRF24L01::DataRate::MBPS_2
  - output_power: NRF24L01::OutputPower::ZERO_DBM
  - retransmit_delay_us: 250
  - retransmit_count: 3
  - payload_mode: NRF24L01::PayloadMode::FIXED_32
  - tx_topic_name: "nrf24l01_tx"
  - rx_topic_name: "nrf24l01_rx"
  - status_topic_name: "nrf24l01_status"
  - spi_timeout_ms: 10
  - tx_timeout_ms: 10
  - recovery_period_ms: 100
  - heartbeat_period_ms: 1000
  - health_check_period_ms: 1000
  - worker_period_ms: 1
  - task_stack_depth: 1536
  - thread_priority: LibXR::Thread::Priority::MEDIUM
template_args: []
required_hardware:
  - spi_nrf24l01
  - nrf24l01_csn
  - nrf24l01_ce
depends: []
=== END MANIFEST === */
// clang-format on
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include "app_framework.hpp"
#include "gpio.hpp"
#include "message.hpp"
#include "semaphore.hpp"
#include "spi.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#if __has_include("lockfree_queue.hpp")
#include "lockfree_queue.hpp"
template <typename T> using NRF24L01Queue = LibXR::LockFreeQueue<T>;
#else
#include "queue/spsc_queue.hpp"
template <typename T> using NRF24L01Queue = LibXR::SPSCQueue<T>;
#endif
class NRF24L01 : public LibXR::Application {
 public:
  static constexpr std::size_t MAX_PAYLOAD_SIZE = 32;
  enum class PayloadMode : uint8_t { FIXED_32, DYNAMIC };
  enum class DataRate : uint8_t { KBPS_250, MBPS_1, MBPS_2 };
  enum class OutputPower : uint8_t { NEG_18_DBM, NEG_12_DBM, NEG_6_DBM, ZERO_DBM };
  enum class Event : uint8_t {
    INITIALIZED, INITIALIZATION_FAILED, RX_RECEIVED, RX_REJECTED,
    TX_SUCCEEDED, TX_FAILED, TX_REJECTED, NOT_READY, HEARTBEAT
  };
  enum class DriverError : uint8_t {
    NONE, INIT_FAILED, SPI, INVALID_DEVICE_STATUS, INVALID_TX_LENGTH,
    INVALID_RX_WIDTH, MAX_RETRIES, TX_TIMEOUT, NOT_READY
  };
  struct TxRequest {
    uint32_t request_id = 0; uint8_t length = 0;
    std::array<uint8_t, MAX_PAYLOAD_SIZE> data{};
  };
  struct RxFrame {
    uint32_t sequence = 0; uint8_t length = 0;
    std::array<uint8_t, MAX_PAYLOAD_SIZE> data{};
  };
  struct Status {
    Event event = Event::HEARTBEAT; DriverError error = DriverError::NONE;
    LibXR::ErrorCode libxr_error = LibXR::ErrorCode::OK; uint8_t chip_status = 0;
    uint32_t request_id = 0; bool online = false;
    uint32_t consecutive_errors = 0, tx_success = 0, tx_failed = 0;
    uint32_t rx_count = 0, sequence = 0;
  };
  NRF24L01(LibXR::HardwareContainer& hw, LibXR::ApplicationManager& app,
           std::array<uint8_t, 5> tx_address, std::array<uint8_t, 5> rx_address,
           uint8_t rf_channel, DataRate data_rate, OutputPower output_power,
           uint16_t retransmit_delay_us, uint8_t retransmit_count,
           PayloadMode payload_mode, const char* tx_topic_name,
           const char* rx_topic_name, const char* status_topic_name,
           uint32_t spi_timeout_ms, uint32_t tx_timeout_ms,
           uint32_t recovery_period_ms, uint32_t heartbeat_period_ms,
           uint32_t health_check_period_ms, uint32_t worker_period_ms,
           std::size_t task_stack_depth, LibXR::Thread::Priority priority)
      : params_{tx_address, rx_address, rf_channel, data_rate, output_power,
                retransmit_delay_us, retransmit_count, payload_mode,
                tx_timeout_ms, recovery_period_ms, heartbeat_period_ms,
                health_check_period_ms, worker_period_ms},
        tx_topic_(LibXR::Topic::CreateTopic<TxRequest>(tx_topic_name)),
        rx_topic_(LibXR::Topic::CreateTopic<RxFrame>(rx_topic_name)),
        status_topic_(LibXR::Topic::CreateTopic<Status>(status_topic_name)),
        tx_queue_(4), tx_subscriber_(tx_topic_, tx_queue_),
        spi_operation_(spi_semaphore_, spi_timeout_ms) {
    spi_ = hw.FindOrExit<LibXR::SPI>({"spi_nrf24l01", "spi2"});
    csn_ = hw.FindOrExit<LibXR::GPIO>({"nrf24l01_csn", "spi2_cs"});
    ce_ = hw.FindOrExit<LibXR::GPIO>({"nrf24l01_ce", "ce"});
    app.Register(*this);
    thread_.Create(this, ThreadFunc, "nrf24l01", task_stack_depth, priority);
  }
  LibXR::Topic& TxTopic() { return tx_topic_; }
  LibXR::Topic& RxTopic() { return rx_topic_; }
  LibXR::Topic& StatusTopic() { return status_topic_; }
  [[nodiscard]] bool IsOnline() const { return online_snapshot_.load(); }
  [[nodiscard]] DriverError LastError() const { return error_snapshot_.load(); }
  void OnMonitor() override {}
 private:
  struct Parameters {
    std::array<uint8_t, 5> tx_address, rx_address;
    uint8_t rf_channel; DataRate data_rate; OutputPower output_power;
    uint16_t retransmit_delay_us; uint8_t retransmit_count;
    PayloadMode payload_mode;
    uint32_t tx_timeout_ms, recovery_period_ms, heartbeat_period_ms;
    uint32_t health_check_period_ms, worker_period_ms;
  };
  enum Command : uint8_t {
    R_REGISTER = 0x00, W_REGISTER = 0x20, R_RX_PL_WID = 0x60,
    R_RX_PAYLOAD = 0x61, W_TX_PAYLOAD = 0xA0, FLUSH_TX = 0xE1,
    FLUSH_RX = 0xE2, ACTIVATE = 0x50, NOP = 0xFF
  };
  enum Register : uint8_t {
    CONFIG = 0x00, EN_AA = 0x01, EN_RXADDR = 0x02, SETUP_AW = 0x03,
    SETUP_RETR = 0x04, RF_CH = 0x05, RF_SETUP = 0x06, STATUS = 0x07,
    RX_ADDR_P0 = 0x0A, TX_ADDR = 0x10, RX_PW_P0 = 0x11,
    FIFO_STATUS = 0x17, DYNPD = 0x1C, FEATURE = 0x1D
  };
  static constexpr uint8_t STATUS_MAX_RT = 0x10, STATUS_TX_DS = 0x20;
  static constexpr uint8_t STATUS_RX_DR = 0x40, FIFO_RX_EMPTY = 0x01;
  static constexpr uint8_t CONFIG_BASE = 0x08;
  static void ThreadFunc(NRF24L01* self) {
    self->Initialize();
    while (true) {
      self->Step();
      LibXR::Thread::Sleep(self->params_.worker_period_ms == 0
                               ? 1 : self->params_.worker_period_ms);
    }
  }
  void Step() {
    const uint32_t now = LibXR::Thread::GetTime();
    if (!online_) {
      if (static_cast<uint32_t>(now - last_recovery_ms_) >=
          params_.recovery_period_ms) {
        last_recovery_ms_ = now;
        Initialize();
      }
      ProcessTxRequest();
      return;
    }
    if (!PollReceive() || ProcessTxRequest()) return;
    const uint32_t health = params_.health_check_period_ms == 0
                                ? 1000 : params_.health_check_period_ms;
    if (static_cast<uint32_t>(now - last_health_check_ms_) >= health) {
      const auto result = ValidateConfiguration();
      if (result != LibXR::ErrorCode::OK) {
        MarkOffline(result == LibXR::ErrorCode::CHECK_ERR
                        ? DriverError::INVALID_DEVICE_STATUS : DriverError::SPI,
                    result);
        return;
      }
      last_health_check_ms_ = now;
    }
    if (params_.heartbeat_period_ms != 0 &&
        static_cast<uint32_t>(now - last_heartbeat_ms_) >=
            params_.heartbeat_period_ms) {
      last_heartbeat_ms_ = now;
      PublishStatus(Event::HEARTBEAT);
    }
  }
  LibXR::ErrorCode Transfer(uint8_t command, LibXR::ConstRawData write,
                            LibXR::RawData read, uint8_t* status = nullptr) {
    const std::size_t size = write.size_ > read.size_ ? write.size_ : read.size_;
    if (size > MAX_PAYLOAD_SIZE) return LibXR::ErrorCode::SIZE_ERR;
    tx_buffer_.fill(NOP);
    rx_buffer_.fill(0);
    tx_buffer_[0] = command;
    if (write.size_ != 0) std::memcpy(tx_buffer_.data() + 1, write.addr_, write.size_);
    csn_->Write(false);
    const auto result = spi_->ReadAndWrite({rx_buffer_.data(), size + 1},
                                           {tx_buffer_.data(), size + 1},
                                           spi_operation_);
    csn_->Write(true);
    if (result != LibXR::ErrorCode::OK) return result;
    if (status != nullptr) *status = rx_buffer_[0];
    if (read.size_ != 0) std::memcpy(read.addr_, rx_buffer_.data() + 1, read.size_);
    return LibXR::ErrorCode::OK;
  }
  LibXR::ErrorCode WriteRegister(uint8_t reg, uint8_t value) {
    return Transfer(W_REGISTER | reg, {&value, 1}, {});
  }
  LibXR::ErrorCode WriteRegisters(uint8_t reg, LibXR::ConstRawData data) {
    return Transfer(W_REGISTER | reg, data, {});
  }
  LibXR::ErrorCode ReadRegister(uint8_t reg, uint8_t& value) {
    return Transfer(R_REGISTER | reg, {}, {&value, 1});
  }
  LibXR::ErrorCode ReadRegisters(uint8_t reg, LibXR::RawData data) {
    return Transfer(R_REGISTER | reg, {}, data);
  }
  LibXR::ErrorCode CommandOnly(uint8_t command) { return Transfer(command, {}, {}); }
  uint8_t BuildRfSetup() const {
    uint8_t value = static_cast<uint8_t>(params_.output_power) << 1U;
    if (params_.data_rate == DataRate::MBPS_2) value |= 0x08;
    if (params_.data_rate == DataRate::KBPS_250) value |= 0x20;
    return value;
  }
  uint8_t BuildRetransmit() const {
    uint32_t delay = params_.retransmit_delay_us;
    if (delay < 250) delay = 250;
    if (delay > 4000) delay = 4000;
    const uint8_t count = params_.retransmit_count > 15 ? 15 : params_.retransmit_count;
    return static_cast<uint8_t>((((delay + 249U) / 250U) - 1U) << 4U) | count;
  }
  uint32_t EffectiveTxTimeoutMs() const {
    uint32_t delay = params_.retransmit_delay_us;
    if (delay < 250) delay = 250;
    if (delay > 4000) delay = 4000;
    const uint32_t count = params_.retransmit_count > 15 ? 15 : params_.retransmit_count;
    const uint32_t required =
        (delay * count + 2000U * (count + 1U) + 2999U) / 1000U;
    return params_.tx_timeout_ms > required ? params_.tx_timeout_ms : required;
  }
  LibXR::ErrorCode ValidateConfiguration(uint8_t config = CONFIG_BASE | 0x03) {
    const uint8_t expected[][2] = {
        {CONFIG, config}, {EN_AA, 1}, {EN_RXADDR, 1}, {SETUP_AW, 3},
        {SETUP_RETR, BuildRetransmit()}, {RF_CH, params_.rf_channel},
        {RF_SETUP, BuildRfSetup()},
        {FEATURE, static_cast<uint8_t>(params_.payload_mode == PayloadMode::DYNAMIC ? 4 : 0)},
        {DYNPD, static_cast<uint8_t>(params_.payload_mode == PayloadMode::DYNAMIC ? 1 : 0)},
        {RX_PW_P0, static_cast<uint8_t>(params_.payload_mode == PayloadMode::FIXED_32 ? 32 : 0)}};
    for (const auto& item : expected) {
      uint8_t actual = 0;
      const auto result = ReadRegister(item[0], actual);
      if (result != LibXR::ErrorCode::OK) return result;
      if (actual != item[1]) return LibXR::ErrorCode::CHECK_ERR;
    }
    std::array<uint8_t, 5> rx{}, tx{};
    auto result = ReadRegisters(RX_ADDR_P0, {rx.data(), rx.size()});
    if (result == LibXR::ErrorCode::OK)
      result = ReadRegisters(TX_ADDR, {tx.data(), tx.size()});
    if (result != LibXR::ErrorCode::OK) return result;
    const auto& expected_rx = (config & 1U) ? params_.rx_address : params_.tx_address;
    return rx == expected_rx && tx == params_.tx_address
               ? LibXR::ErrorCode::OK : LibXR::ErrorCode::CHECK_ERR;
  }
  bool ConfigurePayloadMode() {
    const uint8_t feature = params_.payload_mode == PayloadMode::DYNAMIC ? 4 : 0;
    const uint8_t dynpd = params_.payload_mode == PayloadMode::DYNAMIC ? 1 : 0;
    uint8_t readback = 0;
    if (WriteRegister(FEATURE, feature) != LibXR::ErrorCode::OK ||
        ReadRegister(FEATURE, readback) != LibXR::ErrorCode::OK) return false;
    if (readback != feature && params_.payload_mode == PayloadMode::DYNAMIC) {
      const uint8_t magic = 0x73;
      if (Transfer(ACTIVATE, {&magic, 1}, {}) != LibXR::ErrorCode::OK ||
          WriteRegister(FEATURE, feature) != LibXR::ErrorCode::OK ||
          ReadRegister(FEATURE, readback) != LibXR::ErrorCode::OK) return false;
    }
    return readback == feature &&
           WriteRegister(DYNPD, dynpd) == LibXR::ErrorCode::OK &&
           WriteRegister(RX_PW_P0, params_.payload_mode == PayloadMode::FIXED_32
                                        ? MAX_PAYLOAD_SIZE : 0) == LibXR::ErrorCode::OK;
  }
  bool SetMode(uint8_t config, bool ce_high) {
    ce_->Write(false);
    if (WriteRegister(CONFIG, config) != LibXR::ErrorCode::OK) return false;
    if (ce_high) LibXR::Timebase::DelayMicroseconds(1500);
    ce_->Write(true);
    if (!ce_high) {
      LibXR::Timebase::DelayMicroseconds(15);
      ce_->Write(false);
    }
    return true;
  }
  bool Initialize() {
    online_ = false;
    hardware_configured_ = false;
    auto result = spi_->SetConfig(
        {LibXR::SPI::ClockPolarity::LOW, LibXR::SPI::ClockPhase::EDGE_1,
         spi_->CalcPrescaler(10000000, 0, true), false});
    if (result == LibXR::ErrorCode::OK)
      result = csn_->SetConfig(
          {LibXR::GPIO::Direction::OUTPUT_PUSH_PULL, LibXR::GPIO::Pull::NONE});
    if (result == LibXR::ErrorCode::OK)
      result = ce_->SetConfig(
          {LibXR::GPIO::Direction::OUTPUT_PUSH_PULL, LibXR::GPIO::Pull::NONE});
    if (result != LibXR::ErrorCode::OK) {
      MarkOffline(DriverError::INIT_FAILED, result);
      return false;
    }
    hardware_configured_ = true;
    csn_->Write(true);
    ce_->Write(false);
    const uint8_t setup[][2] = {
        {CONFIG, CONFIG_BASE}, {EN_AA, 1}, {EN_RXADDR, 1}, {SETUP_AW, 3},
        {SETUP_RETR, BuildRetransmit()}, {RF_CH, params_.rf_channel},
        {RF_SETUP, BuildRfSetup()}};
    for (const auto& item : setup)
      if (WriteRegister(item[0], item[1]) != LibXR::ErrorCode::OK) {
        MarkOffline(DriverError::INIT_FAILED, LibXR::ErrorCode::FAILED);
        return false;
      }
    if (!ConfigurePayloadMode() ||
        WriteRegisters(RX_ADDR_P0, {params_.rx_address.data(), 5}) != LibXR::ErrorCode::OK ||
        WriteRegisters(TX_ADDR, {params_.tx_address.data(), 5}) != LibXR::ErrorCode::OK ||
        CommandOnly(FLUSH_TX) != LibXR::ErrorCode::OK ||
        CommandOnly(FLUSH_RX) != LibXR::ErrorCode::OK ||
        WriteRegister(STATUS, 0x70) != LibXR::ErrorCode::OK ||
        !SetMode(CONFIG_BASE | 0x03, true) ||
        ValidateConfiguration() != LibXR::ErrorCode::OK) {
      MarkOffline(DriverError::INIT_FAILED, LibXR::ErrorCode::FAILED);
      return false;
    }
    online_ = true;
    last_error_ = DriverError::NONE;
    consecutive_errors_ = 0;
    last_heartbeat_ms_ = last_health_check_ms_ = LibXR::Thread::GetTime();
    PublishStatus(Event::INITIALIZED);
    return true;
  }
  bool ValidStatus(uint8_t status) const {
    return status != 0xFF && (status & (STATUS_MAX_RT | STATUS_TX_DS)) !=
                                 (STATUS_MAX_RT | STATUS_TX_DS);
  }
  void PublishStatus(Event event, DriverError error = DriverError::NONE,
                     LibXR::ErrorCode libxr_error = LibXR::ErrorCode::OK,
                     uint8_t chip_status = 0, uint32_t request_id = 0) {
    online_snapshot_.store(online_);
    error_snapshot_.store(last_error_);
    Status status{event, error, libxr_error, chip_status, request_id, online_,
                  consecutive_errors_, tx_success_, tx_failed_, rx_count_,
                  status_sequence_++};
    status_topic_.Publish(status);
  }
  void MarkOffline(DriverError error, LibXR::ErrorCode code, uint8_t status = 0) {
    online_ = false;
    if (hardware_configured_) ce_->Write(false);
    last_error_ = error;
    ++consecutive_errors_;
    last_recovery_ms_ = LibXR::Thread::GetTime();
    PublishStatus(Event::INITIALIZATION_FAILED, error, code, status);
  }
  void MarkTxOffline(const TxRequest& request, DriverError error,
                     LibXR::ErrorCode code, uint8_t status = 0) {
    online_ = false;
    if (hardware_configured_) ce_->Write(false);
    last_error_ = error;
    ++consecutive_errors_;
    ++tx_failed_;
    last_recovery_ms_ = LibXR::Thread::GetTime();
    PublishStatus(Event::TX_FAILED, error, code, status, request.request_id);
  }
  bool PollReceive() {
    uint8_t status = 0;
    auto result = Transfer(NOP, {}, {}, &status);
    if (result != LibXR::ErrorCode::OK) { MarkOffline(DriverError::SPI, result); return false; }
    if (!ValidStatus(status)) {
      MarkOffline(DriverError::INVALID_DEVICE_STATUS, LibXR::ErrorCode::STATE_ERR, status);
      return false;
    }
    uint8_t fifo = FIFO_RX_EMPTY;
    result = ReadRegister(FIFO_STATUS, fifo);
    if (result != LibXR::ErrorCode::OK) { MarkOffline(DriverError::SPI, result, status); return false; }
    if ((status & STATUS_RX_DR) == 0 && (fifo & FIFO_RX_EMPTY) != 0) return true;
    uint8_t length = MAX_PAYLOAD_SIZE;
    if (params_.payload_mode == PayloadMode::DYNAMIC)
      result = Transfer(R_RX_PL_WID, {}, {&length, 1});
    if (result != LibXR::ErrorCode::OK) { MarkOffline(DriverError::SPI, result, status); return false; }
    if (length == 0 || length > MAX_PAYLOAD_SIZE) {
      result = CommandOnly(FLUSH_RX);
      if (result == LibXR::ErrorCode::OK)
        result = WriteRegister(STATUS, STATUS_RX_DR);
      if (result != LibXR::ErrorCode::OK) {
        MarkOffline(DriverError::SPI, result, status);
        return false;
      }
      last_error_ = DriverError::INVALID_RX_WIDTH;
      ++consecutive_errors_;
      PublishStatus(Event::RX_REJECTED, last_error_, LibXR::ErrorCode::SIZE_ERR, status);
      return false;
    }
    RxFrame frame{rx_sequence_++, length, {}};
    result = Transfer(R_RX_PAYLOAD, {}, {frame.data.data(), length});
    if (result == LibXR::ErrorCode::OK) result = WriteRegister(STATUS, STATUS_RX_DR);
    if (result != LibXR::ErrorCode::OK) { MarkOffline(DriverError::SPI, result, status); return false; }
    ++rx_count_;
    last_error_ = DriverError::NONE;
    consecutive_errors_ = 0;
    rx_topic_.Publish(frame);
    PublishStatus(Event::RX_RECEIVED);
    return true;
  }
  void Send(const TxRequest& request) {
    if (request.length == 0 || request.length > MAX_PAYLOAD_SIZE) {
      last_error_ = DriverError::INVALID_TX_LENGTH;
      ++tx_failed_;
      ++consecutive_errors_;
      PublishStatus(Event::TX_REJECTED, last_error_, LibXR::ErrorCode::SIZE_ERR,
                    0, request.request_id);
      return;
    }
    ce_->Write(false);
    std::array<uint8_t, MAX_PAYLOAD_SIZE> payload{};
    std::memcpy(payload.data(), request.data.data(), request.length);
    const std::size_t length = params_.payload_mode == PayloadMode::FIXED_32
                                   ? MAX_PAYLOAD_SIZE : request.length;
    if (WriteRegister(STATUS, STATUS_MAX_RT | STATUS_TX_DS) != LibXR::ErrorCode::OK ||
        WriteRegisters(TX_ADDR, {params_.tx_address.data(), 5}) != LibXR::ErrorCode::OK ||
        WriteRegisters(RX_ADDR_P0, {params_.tx_address.data(), 5}) != LibXR::ErrorCode::OK ||
        Transfer(W_TX_PAYLOAD, {payload.data(), length}, {}) != LibXR::ErrorCode::OK ||
        !SetMode(CONFIG_BASE | 0x02, false)) {
      MarkTxOffline(request, DriverError::SPI, LibXR::ErrorCode::FAILED);
      return;
    }
    uint8_t status = 0;
    const uint32_t start = LibXR::Thread::GetTime();
    DriverError result = DriverError::TX_TIMEOUT;
    while (static_cast<uint32_t>(LibXR::Thread::GetTime() - start) <
           EffectiveTxTimeoutMs()) {
      const auto transfer = Transfer(NOP, {}, {}, &status);
      if (transfer != LibXR::ErrorCode::OK || !ValidStatus(status)) {
        MarkTxOffline(request,
                      transfer != LibXR::ErrorCode::OK ? DriverError::SPI
                                                       : DriverError::INVALID_DEVICE_STATUS,
                      transfer != LibXR::ErrorCode::OK ? transfer
                                                       : LibXR::ErrorCode::STATE_ERR,
                      status);
        return;
      }
      if (status & STATUS_TX_DS) { result = DriverError::NONE; break; }
      if (status & STATUS_MAX_RT) { result = DriverError::MAX_RETRIES; break; }
      LibXR::Thread::Yield();
    }
    if (result == DriverError::TX_TIMEOUT) {
      const auto validation = ValidateConfiguration(CONFIG_BASE | 0x02);
      if (validation != LibXR::ErrorCode::OK) {
        MarkTxOffline(request, validation == LibXR::ErrorCode::CHECK_ERR
                                   ? DriverError::INVALID_DEVICE_STATUS : DriverError::SPI,
                      validation, status);
        return;
      }
    }
    auto cleanup = WriteRegister(STATUS, STATUS_MAX_RT | STATUS_TX_DS);
    if (cleanup == LibXR::ErrorCode::OK && result != DriverError::NONE)
      cleanup = CommandOnly(FLUSH_TX);
    if (cleanup == LibXR::ErrorCode::OK)
      cleanup = WriteRegisters(RX_ADDR_P0, {params_.rx_address.data(), 5});
    if (cleanup != LibXR::ErrorCode::OK || !SetMode(CONFIG_BASE | 0x03, true)) {
      MarkTxOffline(request, DriverError::SPI,
                    cleanup == LibXR::ErrorCode::OK ? LibXR::ErrorCode::FAILED : cleanup,
                    status);
      return;
    }
    last_error_ = result;
    if (result == DriverError::NONE) {
      ++tx_success_;
      consecutive_errors_ = 0;
      PublishStatus(Event::TX_SUCCEEDED, result, LibXR::ErrorCode::OK,
                    status, request.request_id);
    } else {
      ++tx_failed_;
      ++consecutive_errors_;
      PublishStatus(Event::TX_FAILED, result,
                    result == DriverError::TX_TIMEOUT ? LibXR::ErrorCode::TIMEOUT
                                                      : LibXR::ErrorCode::NO_RESPONSE,
                    status, request.request_id);
    }
  }
  bool ProcessTxRequest() {
    TxRequest request;
    if (tx_queue_.Pop(request) != LibXR::ErrorCode::OK) return false;
    if (!online_) {
      ++tx_failed_;
      ++consecutive_errors_;
      last_error_ = DriverError::NOT_READY;
      PublishStatus(Event::NOT_READY, last_error_, LibXR::ErrorCode::STATE_ERR,
                    0, request.request_id);
    } else Send(request);
    return true;
  }
  Parameters params_;
  LibXR::SPI* spi_ = nullptr; LibXR::GPIO* csn_ = nullptr; LibXR::GPIO* ce_ = nullptr;
  LibXR::Topic tx_topic_, rx_topic_, status_topic_;
  NRF24L01Queue<TxRequest> tx_queue_;
  LibXR::Topic::QueuedSubscriber tx_subscriber_;
  LibXR::Semaphore spi_semaphore_; LibXR::SPI::OperationRW spi_operation_;
  LibXR::Thread thread_;
  std::array<uint8_t, 33> tx_buffer_{}, rx_buffer_{};
  bool online_ = false, hardware_configured_ = false;
  DriverError last_error_ = DriverError::NONE;
  std::atomic<bool> online_snapshot_{false};
  std::atomic<DriverError> error_snapshot_{DriverError::NONE};
  uint32_t consecutive_errors_ = 0, tx_success_ = 0, tx_failed_ = 0;
  uint32_t rx_count_ = 0, rx_sequence_ = 0, status_sequence_ = 0;
  uint32_t last_recovery_ms_ = 0, last_heartbeat_ms_ = 0;
  uint32_t last_health_check_ms_ = 0;
};
