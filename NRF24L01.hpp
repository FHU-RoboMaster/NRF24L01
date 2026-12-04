#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: NRF24L01 无线收发模块：独立线程独占 SPI/GPIO，通过 Topic 提供收发与状态报告 / Thread-owned NRF24L01 wireless transceiver with LibXR Topic transport and status reporting
depends: []
=== END MANIFEST === */
// clang-format on

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "gpio.hpp"
#include "libxr_assert.hpp"
#include "libxr_def.hpp"
#include "message.hpp"
#include "queue.hpp"
#include "semaphore.hpp"
#include "spi.hpp"
#include "thread.hpp"
#include "timebase.hpp"

/**
 * @brief NRF24L01 2.4 GHz 无线收发模块，由独立工作线程独占 SPI 与 CSN/CE 引脚，
 *        通过三个 LibXR::Topic 实现发送请求接收、接收帧发布与运行状态上报。
 *        Thread-owned NRF24L01 2.4 GHz wireless transceiver module with exclusive
 *        SPI and CSN/CE GPIO ownership, exposing TX, RX, and status over three
 *        LibXR::Topic channels.
 * @note 实例以及传入的 `spi`、`csn`、`ce` 必须在工作线程运行期间持续有效且由本实例独占。
 *       `tx_topic` 仅支持单一逻辑发布者（底层使用容量为 4 的 `SPSCQueue`）。
 *       The instance and bound `spi`, `csn`, and `ce` references must outlive the
 *       worker thread and remain exclusively owned by this instance. `tx_topic`
 *       supports a single logical publisher backed by a 4-slot `SPSCQueue`.
 */
class NRF24L01
{
 public:
  /// 最大单帧载荷字节数 / Maximum payload length in bytes
  static constexpr std::size_t MAX_PAYLOAD_SIZE = 32;
  /// 地址宽度（字节） / Radio address width in bytes
  static constexpr std::size_t ADDRESS_SIZE = 5;
  /// 允许的最大射频频道号 / Maximum valid RF channel index (2400 + ch MHz)
  static constexpr uint8_t MAX_RF_CHANNEL = 125;
  /// 发送请求队列容量 / Capacity of the TX request SPSC queue
  static constexpr std::size_t TX_QUEUE_CAPACITY = 4;

  /// 5 字节无线地址类型 / 5-byte radio address type
  using Address = std::array<uint8_t, ADDRESS_SIZE>;

  /**
   * @brief 载荷长度模式 / Payload length mode.
   */
  enum class PayloadMode : uint8_t
  {
    FIXED_32,  ///< 固定 32 字节载荷 / Fixed 32-byte payload
    DYNAMIC,   ///< 动态载荷长度（1..32 字节） / Dynamic payload length (1..32 bytes)
  };

  /**
   * @brief 空中通信速率 / Air data rate.
   */
  enum class DataRate : uint8_t
  {
    KBPS_250,  ///< 250 kbps
    MBPS_1,    ///< 1 Mbps
    MBPS_2,    ///< 2 Mbps
  };

  /**
   * @brief 射频发射功率 / RF transmit output power.
   */
  enum class OutputPower : uint8_t
  {
    NEG_18_DBM,  ///< -18 dBm
    NEG_12_DBM,  ///< -12 dBm
    NEG_6_DBM,   ///< -6 dBm
    ZERO_DBM,    ///< 0 dBm
  };

  /**
   * @brief 状态 Topic 上报的事件类型 / Event type reported on the status Topic.
   */
  enum class Event : uint8_t
  {
    INITIALIZED,            ///< 芯片初始化并校验成功 / Chip initialized and verified
    INITIALIZATION_FAILED,  ///< 初始化失败或运行中离线 / Init failed or offline
    RX_RECEIVED,            ///< 收到一帧有效数据 / Valid RX frame received
    RX_REJECTED,            ///< 接收载荷宽度非法并丢弃 / Invalid RX width rejected
    TX_SUCCEEDED,           ///< 发送并收到应答成功 / TX succeeded with ACK
    TX_FAILED,              ///< 发送超时、达最大重传或总线异常 / TX failed
    TX_REJECTED,            ///< 发送请求长度非法 / Invalid TX request length rejected
    NOT_READY,              ///< 模块离线时收到发送请求 / TX request while offline
    HEARTBEAT,              ///< 周期在线心跳 / Periodic online heartbeat
  };

  /**
   * @brief 驱动错误码 / Driver-level error code.
   */
  enum class DriverError : uint8_t
  {
    NONE,                   ///< 无错误 / No error
    INIT_FAILED,            ///< 硬件或寄存器初始化失败 / Hardware or register init failed
    SPI,                    ///< SPI 传输失败 / SPI transfer failed
    INVALID_DEVICE_STATUS,  ///< 状态寄存器或配置回读异常 / Invalid status or readback
    INVALID_TX_LENGTH,      ///< 发送长度不在 1..32 范围内 / TX length outside 1..32
    INVALID_RX_WIDTH,       ///< 接收宽度不在 1..32 范围内 / RX width outside 1..32
    MAX_RETRIES,            ///< 达到最大自动重传次数 / Maximum auto-retransmits reached
    TX_TIMEOUT,             ///< 等待发送完成超时 / Timed out waiting for TX completion
    NOT_READY,              ///< 芯片当前离线 / Transceiver is currently offline
  };

  /**
   * @brief 应用发布到 TX Topic 的发送请求 / TX request published to the TX Topic.
   */
  struct TxRequest
  {
    uint32_t request_id = 0;                       ///< 请求编号 / Caller request ID
    uint8_t length = 0;                            ///< 有效载荷长度（1..32）
                                                   ///< Valid payload length (1..32)
    std::array<uint8_t, MAX_PAYLOAD_SIZE> data{};  ///< 载荷字节 / Payload bytes
  };

  /**
   * @brief 模块发布到 RX Topic 的接收帧 / RX frame published to the RX Topic.
   */
  struct RxFrame
  {
    uint32_t sequence = 0;  ///< 单调递增接收序号
                            ///< Monotonically increasing RX sequence
    uint8_t length = 0;     ///< 有效载荷长度（1..32）
                            ///< Valid payload length (1..32)
    std::array<uint8_t, MAX_PAYLOAD_SIZE> data{};  ///< 载荷字节 / Payload bytes
  };

  /**
   * @brief 模块发布到状态 Topic 的运行状态快照 / Runtime status snapshot published on
   *        the status Topic.
   */
  struct Status
  {
    Event event = Event::HEARTBEAT;         ///< 触发本次上报的事件 / Triggering event
    DriverError error = DriverError::NONE;  ///< 驱动错误码 / Driver error code
    LibXR::ErrorCode libxr_error = LibXR::ErrorCode::OK;  ///< 底层 LibXR 错误码
                                                          ///< Underlying LibXR error code
    uint8_t chip_status = 0;          ///< 芯片 STATUS 寄存器值 / Chip STATUS byte
    uint32_t request_id = 0;          ///< 关联的发送请求编号 / Associated TX ID
    bool online = false;              ///< 模块当前是否在线 / Current online state
    uint32_t consecutive_errors = 0;  ///< 连续错误计数 / Consecutive error count
    uint32_t tx_success = 0;          ///< 发送成功计数 / TX success count
    uint32_t tx_failed = 0;           ///< 发送失败计数 / TX failure count
    uint32_t rx_count = 0;            ///< 接收成功计数 / RX frame count
    uint32_t sequence = 0;            ///< 状态上报序号 / Status report sequence
  };

  /**
   * @brief 模块配置参数 / Module configuration parameters.
   */
  struct Param
  {
    Address tx_address;             ///< 5 字节发送地址 / 5-byte TX address
    Address rx_address;             ///< 5 字节接收地址 / 5-byte RX address
    uint8_t rf_channel;             ///< 射频频道号（0..125，2400 + ch MHz）
                                    ///< RF channel index (0..125, 2400 + ch MHz)
    DataRate data_rate;             ///< 空中通信速率 / Air data rate
    OutputPower output_power;       ///< 发射功率 / RF output power
    uint16_t retransmit_delay_us;   ///< 自动重传间隔（微秒，250..4000）
                                    ///< Auto-retransmit delay in us (250..4000)
    uint8_t retransmit_count;       ///< 自动重传次数（0..15）
                                    ///< Auto-retransmit count (0..15)
    PayloadMode payload_mode;       ///< 载荷长度模式 / Payload length mode
    const char* tx_topic_name;      ///< 发送请求 Topic 名称 / TX request Topic name
    const char* rx_topic_name;      ///< 接收帧 Topic 名称 / RX frame Topic name
    const char* status_topic_name;  ///< 状态报告 Topic 名称 / Status report Topic name
    uint32_t spi_timeout_ms;        ///< SPI 传输超时（毫秒） / SPI transfer timeout (ms)
    uint32_t tx_timeout_ms;         ///< 无线发送超时（毫秒） / RF TX timeout (ms)
    uint32_t recovery_period_ms;  ///< 离线恢复周期（毫秒） / Offline recovery period (ms)
    uint32_t heartbeat_period_ms;     ///< 心跳周期（毫秒，0 关闭）
                                      ///< Heartbeat period in ms (0 disables)
    uint32_t health_check_period_ms;  ///< 寄存器健康检查周期（毫秒，0 默认 1000）
                                      ///< Register health-check period in ms (0 -> 1000)
    uint32_t worker_period_ms;  ///< 工作线程轮询周期（毫秒） / Worker loop period (ms)
    uint32_t task_stack_depth;  ///< 工作线程栈深（字节） / Worker stack depth (bytes)
    LibXR::Thread::Priority thread_priority;  ///< 工作线程优先级 / Worker thread priority
  };

  /**
   * @brief 构造 NRF24L01 模块，创建 TX/RX/Status Topic 并启动独占硬件的工作线程。
   *        Construct the NRF24L01 module, create TX/RX/Status Topics, and start the
   *        hardware-owning worker thread.
   * @param spi 独占的 SPI 总线对象 / Exclusively owned SPI bus.
   * @param csn 片选 CSN 引脚（低电平有效） / Active-low chip-select (CSN) GPIO.
   * @param ce 射频使能 CE 引脚 / Chip-enable (CE) GPIO.
   * @param param 射频、Topic、超时与线程配置 / RF, Topic, timeout, and thread config.
   */
  NRF24L01(LibXR::SPI& spi, LibXR::GPIO& csn, LibXR::GPIO& ce,
           const Param& param = {.tx_address = {0x11, 0x22, 0x33, 0x44, 0x55},
                                 .rx_address = {0x11, 0x22, 0x33, 0x44, 0x55},
                                 .rf_channel = 2,
                                 .data_rate = DataRate::MBPS_2,
                                 .output_power = OutputPower::ZERO_DBM,
                                 .retransmit_delay_us = 250,
                                 .retransmit_count = 3,
                                 .payload_mode = PayloadMode::FIXED_32,
                                 .tx_topic_name = "nrf24l01_tx",
                                 .rx_topic_name = "nrf24l01_rx",
                                 .status_topic_name = "nrf24l01_status",
                                 .spi_timeout_ms = 10,
                                 .tx_timeout_ms = 10,
                                 .recovery_period_ms = 100,
                                 .heartbeat_period_ms = 1000,
                                 .health_check_period_ms = 1000,
                                 .worker_period_ms = 1,
                                 .task_stack_depth = 1536,
                                 .thread_priority = LibXR::Thread::Priority::MEDIUM})
      : spi_(spi),
        csn_(csn),
        ce_(ce),
        param_(param),
        tx_topic_(
            LibXR::Topic::CreateTopic<TxRequest>(ValidateTopicName(param.tx_topic_name))),
        rx_topic_(
            LibXR::Topic::CreateTopic<RxFrame>(ValidateTopicName(param.rx_topic_name))),
        status_topic_(LibXR::Topic::CreateTopic<Status>(
            ValidateTopicName(param.status_topic_name))),
        tx_queue_(TX_QUEUE_CAPACITY),
        spi_semaphore_(0),
        spi_operation_(spi_semaphore_, param.spi_timeout_ms)
  {
    ASSERT(param_.rf_channel <= MAX_RF_CHANNEL);
    ASSERT(param_.spi_timeout_ms > 0U && param_.tx_timeout_ms > 0U);
    ASSERT(param_.recovery_period_ms > 0U && param_.worker_period_ms > 0U);
    ASSERT(param_.task_stack_depth > 0U);

    auto tx_callback = LibXR::Topic::Callback::Create(&NRF24L01::OnTxRequest, this);
    tx_topic_.RegisterCallback(tx_callback);

    thread_.Create(this, ThreadFunc, "nrf24l01", param_.task_stack_depth,
                   param_.thread_priority);
  }

  NRF24L01(const NRF24L01&) = delete;
  NRF24L01(NRF24L01&&) = delete;
  NRF24L01& operator=(const NRF24L01&) = delete;
  NRF24L01& operator=(NRF24L01&&) = delete;

  /**
   * @brief 获取发送请求 Topic 引用 / Get the TX request Topic reference.
   * @return 发送请求 Topic / TX request Topic.
   */
  LibXR::Topic& TxTopic() { return tx_topic_; }

  /**
   * @brief 获取接收帧 Topic 引用 / Get the RX frame Topic reference.
   * @return 接收帧 Topic / RX frame Topic.
   */
  LibXR::Topic& RxTopic() { return rx_topic_; }

  /**
   * @brief 获取状态报告 Topic 引用 / Get the status report Topic reference.
   * @return 状态报告 Topic / Status report Topic.
   */
  LibXR::Topic& StatusTopic() { return status_topic_; }

  /**
   * @brief 原子读取当前在线状态快照 / Atomically read the current online snapshot.
   * @return 在线返回 `true`，离线返回 `false` / `true` if online, `false` otherwise.
   */
  [[nodiscard]] bool IsOnline() const
  {
    return online_snapshot_.load(std::memory_order_relaxed) != 0U;
  }

  /**
   * @brief 原子读取最近一次驱动错误码快照 / Atomically read the latest driver error.
   * @return 最近一次驱动错误码 / Latest driver error code.
   */
  [[nodiscard]] DriverError LastError() const
  {
    return static_cast<DriverError>(error_snapshot_.load(std::memory_order_relaxed));
  }

  /**
   * @brief 编码 `RF_SETUP` 寄存器值 / Encode the `RF_SETUP` register value.
   * @param data_rate 空中通信速率 / Air data rate.
   * @param output_power 射频发射功率 / RF output power.
   * @return 寄存器字节值 / Encoded `RF_SETUP` byte.
   */
  static constexpr uint8_t BuildRfSetup(DataRate data_rate, OutputPower output_power)
  {
    uint8_t value = static_cast<uint8_t>(static_cast<uint8_t>(output_power) << 1U);
    if (data_rate == DataRate::MBPS_2)
    {
      value |= 0x08U;
    }
    if (data_rate == DataRate::KBPS_250)
    {
      value |= 0x20U;
    }
    return value;
  }

  /**
   * @brief 编码 `SETUP_RETR` 寄存器值 / Encode the `SETUP_RETR` register value.
   * @param retransmit_delay_us 自动重传间隔（微秒，钳位至 250..4000） /
   *                            Auto-retransmit delay in us (clamped to 250..4000).
   * @param retransmit_count 自动重传次数（钳位至 0..15） /
   *                         Auto-retransmit count (clamped to 0..15).
   * @return 寄存器字节值 / Encoded `SETUP_RETR` byte.
   */
  static constexpr uint8_t BuildRetransmit(uint16_t retransmit_delay_us,
                                           uint8_t retransmit_count)
  {
    uint32_t delay = retransmit_delay_us;
    if (delay < 250U)
    {
      delay = 250U;
    }
    if (delay > 4000U)
    {
      delay = 4000U;
    }
    const uint8_t count = retransmit_count > 15U ? 15U : retransmit_count;
    return static_cast<uint8_t>((((delay + 249U) / 250U) - 1U) << 4U) | count;
  }

  /**
   * @brief 计算考虑自动重传后的有效发送超时时间（毫秒） /
   *        Compute effective TX timeout in ms accounting for auto-retransmits.
   * @param retransmit_delay_us 自动重传间隔（微秒） / Auto-retransmit delay in us.
   * @param retransmit_count 自动重传次数 / Auto-retransmit count.
   * @param configured_timeout_ms 配置的最小发送超时（毫秒） / Configured TX timeout (ms).
   * @return 有效发送超时（毫秒） / Effective TX timeout in ms.
   */
  static constexpr uint32_t EffectiveTxTimeoutMs(uint16_t retransmit_delay_us,
                                                 uint8_t retransmit_count,
                                                 uint32_t configured_timeout_ms)
  {
    uint32_t delay = retransmit_delay_us;
    if (delay < 250U)
    {
      delay = 250U;
    }
    if (delay > 4000U)
    {
      delay = 4000U;
    }
    const uint32_t count = retransmit_count > 15U ? 15U : retransmit_count;
    const uint32_t required = (delay * count + 2000U * (count + 1U) + 2999U) / 1000U;
    return configured_timeout_ms > required ? configured_timeout_ms : required;
  }

  /**
   * @brief 检查芯片 STATUS 字节是否合法 / Validate an NRF24L01 STATUS register byte.
   * @param status 读取到的 STATUS 字节 / Read STATUS register byte.
   * @return 合法返回 `true`，异常（如总线浮空 `0xFF` 或互斥标志同时置位）返回 `false` /
   *         `true` if plausible, `false` on floating bus (`0xFF`) or conflicting flags.
   */
  static constexpr bool ValidStatus(uint8_t status)
  {
    return status != 0xFFU &&
           (status & (STATUS_MAX_RT | STATUS_TX_DS)) != (STATUS_MAX_RT | STATUS_TX_DS);
  }

 private:
  enum Command : uint8_t
  {
    R_REGISTER = 0x00,
    W_REGISTER = 0x20,
    R_RX_PL_WID = 0x60,
    R_RX_PAYLOAD = 0x61,
    W_TX_PAYLOAD = 0xA0,
    FLUSH_TX = 0xE1,
    FLUSH_RX = 0xE2,
    ACTIVATE = 0x50,
    NOP = 0xFF,
  };

  enum Register : uint8_t
  {
    CONFIG = 0x00,
    EN_AA = 0x01,
    EN_RXADDR = 0x02,
    SETUP_AW = 0x03,
    SETUP_RETR = 0x04,
    RF_CH = 0x05,
    RF_SETUP = 0x06,
    STATUS = 0x07,
    RX_ADDR_P0 = 0x0A,
    TX_ADDR = 0x10,
    RX_PW_P0 = 0x11,
    FIFO_STATUS = 0x17,
    DYNPD = 0x1C,
    FEATURE = 0x1D,
  };

  static constexpr uint8_t STATUS_MAX_RT = 0x10;
  static constexpr uint8_t STATUS_TX_DS = 0x20;
  static constexpr uint8_t STATUS_RX_DR = 0x40;
  static constexpr uint8_t FIFO_RX_EMPTY = 0x01;
  static constexpr uint8_t CONFIG_BASE = 0x08;
  static constexpr uint8_t CONFIG_PWR_UP = 0x02;
  static constexpr uint8_t CONFIG_PRIM_RX = 0x01;
  static constexpr uint32_t MAX_SPI_SPEED_HZ = 10000000U;
  static constexpr uint32_t DEFAULT_HEALTH_CHECK_MS = 1000U;

  static const char* ValidateTopicName(const char* topic_name)
  {
    ASSERT(topic_name != nullptr && topic_name[0] != '\0');
    return topic_name;
  }

  static void ThreadFunc(NRF24L01* self)
  {
    self->Initialize();
    while (true)
    {
      self->Step();
      LibXR::Thread::Sleep(self->param_.worker_period_ms);
    }
  }

  void Step()
  {
    const uint32_t now = LibXR::Thread::GetTime();
    if (!online_)
    {
      if (static_cast<uint32_t>(now - last_recovery_ms_) >= param_.recovery_period_ms)
      {
        last_recovery_ms_ = now;
        Initialize();
      }
      ProcessTxRequest();
      return;
    }

    if (!PollReceive() || ProcessTxRequest())
    {
      return;
    }

    const uint32_t health_period = param_.health_check_period_ms == 0U
                                       ? DEFAULT_HEALTH_CHECK_MS
                                       : param_.health_check_period_ms;
    if (static_cast<uint32_t>(now - last_health_check_ms_) >= health_period)
    {
      const auto result = ValidateConfiguration();
      if (result != LibXR::ErrorCode::OK)
      {
        MarkOffline(result == LibXR::ErrorCode::CHECK_ERR
                        ? DriverError::INVALID_DEVICE_STATUS
                        : DriverError::SPI,
                    result);
        return;
      }
      last_health_check_ms_ = now;
    }

    if (param_.heartbeat_period_ms != 0U &&
        static_cast<uint32_t>(now - last_heartbeat_ms_) >= param_.heartbeat_period_ms)
    {
      last_heartbeat_ms_ = now;
      PublishStatus(Event::HEARTBEAT);
    }
  }

  LibXR::ErrorCode Transfer(uint8_t command, LibXR::ConstRawData write,
                            LibXR::RawData read, uint8_t* status = nullptr)
  {
    const std::size_t size = write.size_ > read.size_ ? write.size_ : read.size_;
    if (size > MAX_PAYLOAD_SIZE)
    {
      return LibXR::ErrorCode::SIZE_ERR;
    }

    tx_buffer_.fill(NOP);
    rx_buffer_.fill(0);
    tx_buffer_[0] = command;
    if (write.size_ != 0U)
    {
      std::memcpy(tx_buffer_.data() + 1, write.addr_, write.size_);
    }

    csn_.Write(false);
    const auto result = spi_.ReadAndWrite({rx_buffer_.data(), size + 1},
                                          {tx_buffer_.data(), size + 1}, spi_operation_);
    csn_.Write(true);

    if (result != LibXR::ErrorCode::OK)
    {
      return result;
    }
    if (status != nullptr)
    {
      *status = rx_buffer_[0];
    }
    if (read.size_ != 0U)
    {
      std::memcpy(read.addr_, rx_buffer_.data() + 1, read.size_);
    }
    return LibXR::ErrorCode::OK;
  }

  LibXR::ErrorCode WriteRegister(uint8_t reg, uint8_t value)
  {
    return Transfer(static_cast<uint8_t>(W_REGISTER | reg), {&value, 1}, {});
  }

  LibXR::ErrorCode WriteRegisters(uint8_t reg, LibXR::ConstRawData data)
  {
    return Transfer(static_cast<uint8_t>(W_REGISTER | reg), data, {});
  }

  LibXR::ErrorCode ReadRegister(uint8_t reg, uint8_t& value)
  {
    return Transfer(static_cast<uint8_t>(R_REGISTER | reg), {}, {&value, 1});
  }

  LibXR::ErrorCode ReadRegisters(uint8_t reg, LibXR::RawData data)
  {
    return Transfer(static_cast<uint8_t>(R_REGISTER | reg), {}, data);
  }

  LibXR::ErrorCode CommandOnly(uint8_t command) { return Transfer(command, {}, {}); }

  LibXR::ErrorCode ValidateConfiguration(
      uint8_t config = static_cast<uint8_t>(CONFIG_BASE | CONFIG_PWR_UP | CONFIG_PRIM_RX))
  {
    const uint8_t expected_feature =
        param_.payload_mode == PayloadMode::DYNAMIC ? 0x04U : 0x00U;
    const uint8_t expected_dynpd =
        param_.payload_mode == PayloadMode::DYNAMIC ? 0x01U : 0x00U;
    const uint8_t expected_rx_pw = param_.payload_mode == PayloadMode::FIXED_32
                                       ? static_cast<uint8_t>(MAX_PAYLOAD_SIZE)
                                       : 0x00U;

    const uint8_t expected[][2] = {
        {CONFIG, config},
        {EN_AA, 0x01U},
        {EN_RXADDR, 0x01U},
        {SETUP_AW, 0x03U},
        {SETUP_RETR,
         BuildRetransmit(param_.retransmit_delay_us, param_.retransmit_count)},
        {RF_CH, param_.rf_channel},
        {RF_SETUP, BuildRfSetup(param_.data_rate, param_.output_power)},
        {FEATURE, expected_feature},
        {DYNPD, expected_dynpd},
        {RX_PW_P0, expected_rx_pw},
    };

    for (const auto& item : expected)
    {
      uint8_t actual = 0;
      const auto result = ReadRegister(item[0], actual);
      if (result != LibXR::ErrorCode::OK)
      {
        return result;
      }
      if (actual != item[1])
      {
        return LibXR::ErrorCode::CHECK_ERR;
      }
    }

    Address rx{};
    Address tx{};
    auto result = ReadRegisters(RX_ADDR_P0, {rx.data(), rx.size()});
    if (result == LibXR::ErrorCode::OK)
    {
      result = ReadRegisters(TX_ADDR, {tx.data(), tx.size()});
    }
    if (result != LibXR::ErrorCode::OK)
    {
      return result;
    }

    const Address& expected_rx =
        (config & CONFIG_PRIM_RX) != 0U ? param_.rx_address : param_.tx_address;
    return (rx == expected_rx && tx == param_.tx_address) ? LibXR::ErrorCode::OK
                                                          : LibXR::ErrorCode::CHECK_ERR;
  }

  bool ConfigurePayloadMode()
  {
    const uint8_t feature = param_.payload_mode == PayloadMode::DYNAMIC ? 0x04U : 0x00U;
    const uint8_t dynpd = param_.payload_mode == PayloadMode::DYNAMIC ? 0x01U : 0x00U;
    const uint8_t rx_pw = param_.payload_mode == PayloadMode::FIXED_32
                              ? static_cast<uint8_t>(MAX_PAYLOAD_SIZE)
                              : 0x00U;

    uint8_t readback = 0;
    if (WriteRegister(FEATURE, feature) != LibXR::ErrorCode::OK ||
        ReadRegister(FEATURE, readback) != LibXR::ErrorCode::OK)
    {
      return false;
    }

    // Legacy NRF24L01 (non-plus) chips require ACTIVATE 0x73 before FEATURE becomes
    // writable.
    if (readback != feature && param_.payload_mode == PayloadMode::DYNAMIC)
    {
      const uint8_t magic = 0x73U;
      if (Transfer(ACTIVATE, {&magic, 1}, {}) != LibXR::ErrorCode::OK ||
          WriteRegister(FEATURE, feature) != LibXR::ErrorCode::OK ||
          ReadRegister(FEATURE, readback) != LibXR::ErrorCode::OK)
      {
        return false;
      }
    }

    return readback == feature && WriteRegister(DYNPD, dynpd) == LibXR::ErrorCode::OK &&
           WriteRegister(RX_PW_P0, rx_pw) == LibXR::ErrorCode::OK;
  }

  bool SetMode(uint8_t config, bool ce_high)
  {
    ce_.Write(false);
    if (WriteRegister(CONFIG, config) != LibXR::ErrorCode::OK)
    {
      return false;
    }
    if (ce_high)
    {
      // Datasheet Tpd2stby <= 1.5 ms when powering up into standby/RX.
      LibXR::Timebase::DelayMicroseconds(1500U);
    }
    ce_.Write(true);
    if (!ce_high)
    {
      // Datasheet Thce >= 10 us pulse to launch PTX transmission.
      LibXR::Timebase::DelayMicroseconds(15U);
      ce_.Write(false);
    }
    return true;
  }

  bool Initialize()
  {
    online_ = false;
    hardware_configured_ = false;

    auto result =
        spi_.SetConfig({LibXR::SPI::ClockPolarity::LOW, LibXR::SPI::ClockPhase::EDGE_1,
                        spi_.CalcPrescaler(MAX_SPI_SPEED_HZ, 0, true), false});
    if (result == LibXR::ErrorCode::OK)
    {
      result = csn_.SetConfig(
          {LibXR::GPIO::Direction::OUTPUT_PUSH_PULL, LibXR::GPIO::Pull::NONE});
    }
    if (result == LibXR::ErrorCode::OK)
    {
      result = ce_.SetConfig(
          {LibXR::GPIO::Direction::OUTPUT_PUSH_PULL, LibXR::GPIO::Pull::NONE});
    }
    if (result != LibXR::ErrorCode::OK)
    {
      MarkOffline(DriverError::INIT_FAILED, result);
      return false;
    }

    hardware_configured_ = true;
    csn_.Write(true);
    ce_.Write(false);

    const uint8_t setup[][2] = {
        {CONFIG, CONFIG_BASE},
        {EN_AA, 0x01U},
        {EN_RXADDR, 0x01U},
        {SETUP_AW, 0x03U},
        {SETUP_RETR,
         BuildRetransmit(param_.retransmit_delay_us, param_.retransmit_count)},
        {RF_CH, param_.rf_channel},
        {RF_SETUP, BuildRfSetup(param_.data_rate, param_.output_power)},
    };
    for (const auto& item : setup)
    {
      if (WriteRegister(item[0], item[1]) != LibXR::ErrorCode::OK)
      {
        MarkOffline(DriverError::INIT_FAILED, LibXR::ErrorCode::FAILED);
        return false;
      }
    }

    const uint8_t prx_config =
        static_cast<uint8_t>(CONFIG_BASE | CONFIG_PWR_UP | CONFIG_PRIM_RX);
    if (!ConfigurePayloadMode() ||
        WriteRegisters(RX_ADDR_P0, {param_.rx_address.data(), ADDRESS_SIZE}) !=
            LibXR::ErrorCode::OK ||
        WriteRegisters(TX_ADDR, {param_.tx_address.data(), ADDRESS_SIZE}) !=
            LibXR::ErrorCode::OK ||
        CommandOnly(FLUSH_TX) != LibXR::ErrorCode::OK ||
        CommandOnly(FLUSH_RX) != LibXR::ErrorCode::OK ||
        WriteRegister(STATUS, STATUS_RX_DR | STATUS_TX_DS | STATUS_MAX_RT) !=
            LibXR::ErrorCode::OK ||
        !SetMode(prx_config, true) || ValidateConfiguration() != LibXR::ErrorCode::OK)
    {
      MarkOffline(DriverError::INIT_FAILED, LibXR::ErrorCode::FAILED);
      return false;
    }

    online_ = true;
    last_error_ = DriverError::NONE;
    consecutive_errors_ = 0;
    last_heartbeat_ms_ = LibXR::Thread::GetTime();
    last_health_check_ms_ = last_heartbeat_ms_;
    PublishStatus(Event::INITIALIZED);
    return true;
  }

  void PublishStatus(Event event, DriverError error = DriverError::NONE,
                     LibXR::ErrorCode libxr_error = LibXR::ErrorCode::OK,
                     uint8_t chip_status = 0, uint32_t request_id = 0)
  {
    online_snapshot_.store(online_ ? 1U : 0U, std::memory_order_relaxed);
    error_snapshot_.store(static_cast<uint32_t>(last_error_), std::memory_order_relaxed);
    Status status{event,      error,     libxr_error,         chip_status,
                  request_id, online_,   consecutive_errors_, tx_success_,
                  tx_failed_, rx_count_, status_sequence_++};
    status_topic_.Publish(status);
  }

  void MarkOffline(DriverError error, LibXR::ErrorCode code, uint8_t status = 0)
  {
    online_ = false;
    if (hardware_configured_)
    {
      ce_.Write(false);
    }
    last_error_ = error;
    ++consecutive_errors_;
    last_recovery_ms_ = LibXR::Thread::GetTime();
    PublishStatus(Event::INITIALIZATION_FAILED, error, code, status);
  }

  void MarkTxOffline(const TxRequest& request, DriverError error, LibXR::ErrorCode code,
                     uint8_t status = 0)
  {
    online_ = false;
    if (hardware_configured_)
    {
      ce_.Write(false);
    }
    last_error_ = error;
    ++consecutive_errors_;
    ++tx_failed_;
    last_recovery_ms_ = LibXR::Thread::GetTime();
    PublishStatus(Event::TX_FAILED, error, code, status, request.request_id);
  }

  bool PollReceive()
  {
    uint8_t status = 0;
    auto result = Transfer(NOP, {}, {}, &status);
    if (result != LibXR::ErrorCode::OK)
    {
      MarkOffline(DriverError::SPI, result);
      return false;
    }
    if (!ValidStatus(status))
    {
      MarkOffline(DriverError::INVALID_DEVICE_STATUS, LibXR::ErrorCode::STATE_ERR,
                  status);
      return false;
    }

    uint8_t fifo = FIFO_RX_EMPTY;
    result = ReadRegister(FIFO_STATUS, fifo);
    if (result != LibXR::ErrorCode::OK)
    {
      MarkOffline(DriverError::SPI, result, status);
      return false;
    }
    if ((status & STATUS_RX_DR) == 0U && (fifo & FIFO_RX_EMPTY) != 0U)
    {
      return true;
    }

    uint8_t length = static_cast<uint8_t>(MAX_PAYLOAD_SIZE);
    if (param_.payload_mode == PayloadMode::DYNAMIC)
    {
      result = Transfer(R_RX_PL_WID, {}, {&length, 1});
    }
    if (result != LibXR::ErrorCode::OK)
    {
      MarkOffline(DriverError::SPI, result, status);
      return false;
    }

    if (length == 0U || length > MAX_PAYLOAD_SIZE)
    {
      result = CommandOnly(FLUSH_RX);
      if (result == LibXR::ErrorCode::OK)
      {
        result = WriteRegister(STATUS, STATUS_RX_DR);
      }
      if (result != LibXR::ErrorCode::OK)
      {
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
    if (result == LibXR::ErrorCode::OK)
    {
      result = WriteRegister(STATUS, STATUS_RX_DR);
    }
    if (result != LibXR::ErrorCode::OK)
    {
      MarkOffline(DriverError::SPI, result, status);
      return false;
    }

    ++rx_count_;
    last_error_ = DriverError::NONE;
    consecutive_errors_ = 0;
    rx_topic_.Publish(frame);
    PublishStatus(Event::RX_RECEIVED);
    return true;
  }

  void Send(const TxRequest& request)
  {
    if (request.length == 0U || request.length > MAX_PAYLOAD_SIZE)
    {
      last_error_ = DriverError::INVALID_TX_LENGTH;
      ++tx_failed_;
      ++consecutive_errors_;
      PublishStatus(Event::TX_REJECTED, last_error_, LibXR::ErrorCode::SIZE_ERR, 0,
                    request.request_id);
      return;
    }

    ce_.Write(false);
    std::array<uint8_t, MAX_PAYLOAD_SIZE> payload{};
    std::memcpy(payload.data(), request.data.data(), request.length);
    const std::size_t length =
        param_.payload_mode == PayloadMode::FIXED_32 ? MAX_PAYLOAD_SIZE : request.length;
    const uint8_t ptx_config = static_cast<uint8_t>(CONFIG_BASE | CONFIG_PWR_UP);

    if (WriteRegister(STATUS, STATUS_MAX_RT | STATUS_TX_DS) != LibXR::ErrorCode::OK ||
        WriteRegisters(TX_ADDR, {param_.tx_address.data(), ADDRESS_SIZE}) !=
            LibXR::ErrorCode::OK ||
        WriteRegisters(RX_ADDR_P0, {param_.tx_address.data(), ADDRESS_SIZE}) !=
            LibXR::ErrorCode::OK ||
        Transfer(W_TX_PAYLOAD, {payload.data(), length}, {}) != LibXR::ErrorCode::OK ||
        !SetMode(ptx_config, false))
    {
      MarkTxOffline(request, DriverError::SPI, LibXR::ErrorCode::FAILED);
      return;
    }

    uint8_t status = 0;
    const uint32_t start = LibXR::Thread::GetTime();
    const uint32_t timeout_ms = EffectiveTxTimeoutMs(
        param_.retransmit_delay_us, param_.retransmit_count, param_.tx_timeout_ms);
    DriverError result = DriverError::TX_TIMEOUT;

    while (static_cast<uint32_t>(LibXR::Thread::GetTime() - start) < timeout_ms)
    {
      const auto transfer = Transfer(NOP, {}, {}, &status);
      if (transfer != LibXR::ErrorCode::OK || !ValidStatus(status))
      {
        MarkTxOffline(
            request,
            transfer != LibXR::ErrorCode::OK ? DriverError::SPI
                                             : DriverError::INVALID_DEVICE_STATUS,
            transfer != LibXR::ErrorCode::OK ? transfer : LibXR::ErrorCode::STATE_ERR,
            status);
        return;
      }
      if ((status & STATUS_TX_DS) != 0U)
      {
        result = DriverError::NONE;
        break;
      }
      if ((status & STATUS_MAX_RT) != 0U)
      {
        result = DriverError::MAX_RETRIES;
        break;
      }
      LibXR::Thread::Yield();
    }

    if (result == DriverError::TX_TIMEOUT)
    {
      const auto validation = ValidateConfiguration(ptx_config);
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

    auto cleanup = WriteRegister(STATUS, STATUS_MAX_RT | STATUS_TX_DS);
    if (cleanup == LibXR::ErrorCode::OK && result != DriverError::NONE)
    {
      cleanup = CommandOnly(FLUSH_TX);
    }
    if (cleanup == LibXR::ErrorCode::OK)
    {
      cleanup = WriteRegisters(RX_ADDR_P0, {param_.rx_address.data(), ADDRESS_SIZE});
    }
    const uint8_t prx_config =
        static_cast<uint8_t>(CONFIG_BASE | CONFIG_PWR_UP | CONFIG_PRIM_RX);
    if (cleanup != LibXR::ErrorCode::OK || !SetMode(prx_config, true))
    {
      MarkTxOffline(request, DriverError::SPI,
                    cleanup == LibXR::ErrorCode::OK ? LibXR::ErrorCode::FAILED : cleanup,
                    status);
      return;
    }

    last_error_ = result;
    if (result == DriverError::NONE)
    {
      ++tx_success_;
      consecutive_errors_ = 0;
      PublishStatus(Event::TX_SUCCEEDED, result, LibXR::ErrorCode::OK, status,
                    request.request_id);
    }
    else
    {
      ++tx_failed_;
      ++consecutive_errors_;
      PublishStatus(Event::TX_FAILED, result,
                    result == DriverError::TX_TIMEOUT ? LibXR::ErrorCode::TIMEOUT
                                                      : LibXR::ErrorCode::NO_RESPONSE,
                    status, request.request_id);
    }
  }

  bool ProcessTxRequest()
  {
    TxRequest request{};
    if (tx_queue_.Pop(request) != LibXR::ErrorCode::OK)
    {
      return false;
    }

    if (!online_)
    {
      ++tx_failed_;
      ++consecutive_errors_;
      last_error_ = DriverError::NOT_READY;
      PublishStatus(Event::NOT_READY, last_error_, LibXR::ErrorCode::STATE_ERR, 0,
                    request.request_id);
    }
    else
    {
      Send(request);
    }
    return true;
  }

  static void OnTxRequest(bool in_isr, NRF24L01* self, const TxRequest& request)
  {
    UNUSED(in_isr);
    (void)self->tx_queue_.Push(request);
  }

  LibXR::SPI& spi_;
  LibXR::GPIO& csn_;
  LibXR::GPIO& ce_;
  Param param_;

  LibXR::Topic tx_topic_;
  LibXR::Topic rx_topic_;
  LibXR::Topic status_topic_;
  LibXR::SPSCQueue<TxRequest> tx_queue_;
  LibXR::Semaphore spi_semaphore_;
  LibXR::SPI::OperationRW spi_operation_;
  LibXR::Thread thread_;

  std::array<uint8_t, MAX_PAYLOAD_SIZE + 1> tx_buffer_{};
  std::array<uint8_t, MAX_PAYLOAD_SIZE + 1> rx_buffer_{};
  bool online_ = false;
  bool hardware_configured_ = false;
  DriverError last_error_ = DriverError::NONE;
  std::atomic<uint32_t> online_snapshot_{0U};
  std::atomic<uint32_t> error_snapshot_{static_cast<uint32_t>(DriverError::NONE)};
  uint32_t consecutive_errors_ = 0;
  uint32_t tx_success_ = 0;
  uint32_t tx_failed_ = 0;
  uint32_t rx_count_ = 0;
  uint32_t rx_sequence_ = 0;
  uint32_t status_sequence_ = 0;
  uint32_t last_recovery_ms_ = 0;
  uint32_t last_heartbeat_ms_ = 0;
  uint32_t last_health_check_ms_ = 0;
};
