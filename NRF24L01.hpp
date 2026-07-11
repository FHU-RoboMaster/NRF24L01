#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: Polling NRF24L01 transceiver with LibXR topic transport
constructor_args:
  - config:
      expr: NRF24L01::Config{}
template_args: []
required_hardware:
  - spi_nrf24l01
  - nrf24l01_csn
  - nrf24l01_ce
depends: []
=== END MANIFEST === */
// clang-format on

#include "app_framework.hpp"
#include "gpio.hpp"
#include "message.hpp"
#include "semaphore.hpp"
#include "spi.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

/**
 * @brief 基于轮询状态机的 NRF24L01 无线收发应用模块。
 *
 * @details 模块通过 LibXR SPI/GPIO 驱动芯片，并以三个 Topic 分别接收发送请求、
 * 发布接收帧和发布运行状态。OnMonitor() 每轮最多处理一帧接收数据和一个发送请求，
 * 硬件通信异常时进入离线状态并按配置周期尝试重新初始化。
 */
class NRF24L01 : public LibXR::Application
{
 public:
  static constexpr size_t MAX_PAYLOAD_SIZE = 32;  ///< 芯片单帧载荷上限，单位 byte。

  /** @brief 空中载荷长度模式。固定模式始终收发 32 byte，动态模式允许 1-32 byte。 */
  enum class PayloadMode : uint8_t { FIXED_32, DYNAMIC };
  /** @brief NRF24L01 支持的空中数据速率。 */
  enum class DataRate : uint8_t { KBPS_250, MBPS_1, MBPS_2 };
  /** @brief 射频输出功率档位，枚举顺序与 RF_SETUP 的 RF_PWR 位编码一致。 */
  enum class OutputPower : uint8_t
  {
    NEG_18_DBM,  ///< -18 dBm，最低功率，适合近距离通信或降低无线干扰。
    NEG_12_DBM,  ///< -12 dBm，低功率档位。
    NEG_6_DBM,   ///< -6 dBm，中等功率档位。
    ZERO_DBM     ///< 0 dBm，最高功率，默认配置，对供电稳定性要求最高。
  };
  /** @brief 状态 Topic 中用于描述本次状态快照来源的事件类型。 */
  enum class Event : uint8_t
  {
    INITIALIZED,            ///< 初始化、寄存器配置和回读校验通过，模块进入在线状态。
    INITIALIZATION_FAILED,  ///< 初始化或配置校验失败，模块进入离线恢复流程。
    RX_RECEIVED,            ///< 成功从 RX FIFO 读取并发布一帧接收数据。
    RX_REJECTED,            ///< 接收帧被拒绝，例如动态载荷宽度非法。
    TX_SUCCEEDED,           ///< 发送完成并收到自动应答，STATUS 中通常置位 TX_DS。
    TX_FAILED,              ///< 发送失败，例如达到最大重传次数或等待发送结果超时。
    TX_REJECTED,            ///< 发送请求参数非法，例如长度为 0 或超过 32 byte。
    NOT_READY,              ///< 模块离线时收到发送请求，请求被消费但不会发射。
    HEARTBEAT               ///< 周期心跳，仅发布当前累计状态，不代表新的收发事件。
  };
  /** @brief 模块级错误分类；底层 LibXR 错误同时保存在 Status::libxr_error。 */
  enum class DriverError : uint8_t
  {
    NONE,                   ///< 无错误，常见于初始化成功、收包成功或发送成功。
    INIT_FAILED,            ///< 初始化流程失败，包括寄存器写入、地址配置或回读校验失败。
    SPI,                    ///< SPI 事务失败，通常需要检查 CSN/SCK/MOSI/MISO/DMA。
    INVALID_DEVICE_STATUS,  ///< STATUS 字节异常，例如 0xFF 浮空或结果位组合非法。
    INVALID_TX_LENGTH,      ///< TxRequest.length 不在 1-32 范围内。
    INVALID_RX_WIDTH,       ///< 动态载荷模式下芯片报告的接收宽度为 0 或大于 32。
    MAX_RETRIES,            ///< STATUS.MAX_RT 置位，已发射但未收到 ACK。
    TX_TIMEOUT,             ///< 等待 TX_DS/MAX_RT 超时，可能是 CE、状态位或时序问题。
    NOT_READY               ///< 离线期间收到发送请求，模块没有执行无线发送。
  };

  /** @brief 构造时固定的射频、协议、Topic 和调度配置。 */
  struct Config
  {
    /// 发送地址；发送前同时写入 TX_ADDR 与 RX_ADDR_P0，以接收自动应答。
    std::array<uint8_t, 5> tx_address = {0x11, 0x22, 0x33, 0x44, 0x55};
    /// 常态接收管道 0 的地址；发送结束回到 RX 模式时恢复。
    std::array<uint8_t, 5> rx_address = {0x11, 0x22, 0x33, 0x44, 0x55};
    /// 2.4 GHz 射频频道号，直接写入 RF_CH。
    uint8_t rf_channel = 2;
    /// 空中数据速率。
    DataRate data_rate = DataRate::MBPS_2;
    /// 射频输出功率。
    OutputPower output_power = OutputPower::ZERO_DBM;
    /// 自动重传间隔，写寄存器前钳制到 250-4000 us 并向上取整到 250 us 档位。
    uint16_t retransmit_delay_us = 250;
    /// 自动重传次数，写寄存器前钳制到 0-15。
    uint8_t retransmit_count = 3;
    /// 固定 32 byte 或动态 1-32 byte 载荷模式。
    PayloadMode payload_mode = PayloadMode::FIXED_32;
    /// 发送请求、接收帧和状态快照三个 Topic 的名称。
    const char* tx_topic_name = "nrf24l01_tx";
    const char* rx_topic_name = "nrf24l01_rx";
    const char* status_topic_name = "nrf24l01_status";
    /// 单次 SPI 事务的 LibXR 超时，单位 ms。
    uint32_t spi_timeout_ms = 10;
    /// 发送完成轮询的期望超时；实际值不会短于自动重传所需预算。
    uint32_t tx_timeout_ms = 10;
    /// 离线后重新初始化的最小间隔，单位 ms。
    uint32_t recovery_period_ms = 100;
    /// 在线心跳发布周期，单位 ms；0 表示禁用心跳。
    uint32_t heartbeat_period_ms = 1000;
    /// 在线寄存器回读健康检查周期，单位 ms；0 按 1000 ms 处理。
    uint32_t health_check_period_ms = 1000;
  };

  /** @brief 由调用方发布到发送 Topic 的单槽发送请求。 */
  struct TxRequest
  {
    uint32_t request_id = 0;  ///< 由调用方分配，并原样带入发送结果状态。
    uint8_t length = 0;       ///< 有效数据长度，合法范围为 1-32。
    std::array<uint8_t, MAX_PAYLOAD_SIZE> data = {};  ///< 待发送载荷。
  };

  /** @brief 从接收 Topic 发布的一帧无线数据。 */
  struct RxFrame
  {
    uint32_t sequence = 0;  ///< 成功接收帧的模块内递增序号。
    uint8_t length = 0;     ///< 本帧有效载荷长度。
    std::array<uint8_t, MAX_PAYLOAD_SIZE> data = {};  ///< 接收载荷。
  };

  /** @brief 状态 Topic 发布的事件快照和累计统计。 */
  struct Status
  {
    Event event = Event::HEARTBEAT;             ///< 触发本次发布的事件。
    DriverError error = DriverError::NONE;      ///< 模块级错误分类。
    LibXR::ErrorCode libxr_error = LibXR::ErrorCode::OK;  ///< 底层错误码。
    uint8_t chip_status = 0;                    ///< SPI 命令返回的 STATUS 字节。
    uint32_t request_id = 0;                    ///< 关联发送请求，无关联时为 0。
    bool online = false;                        ///< 发布瞬间模块是否在线。
    uint32_t consecutive_errors = 0;            ///< 最近连续错误次数。
    uint32_t tx_success = 0;                    ///< 累计发送成功数。
    uint32_t tx_failed = 0;                     ///< 累计发送失败/拒绝数。
    uint32_t rx_count = 0;                      ///< 累计成功接收数。
    uint32_t sequence = 0;                      ///< 状态快照递增序号。
  };

  /** @brief 使用默认 Config 构造并注册模块。 */
  NRF24L01(LibXR::HardwareContainer& hw, LibXR::ApplicationManager& app);
  /**
   * @brief 使用指定配置构造并注册模块，随后立即尝试初始化芯片。
   * @param hw 含 SPI、CSN 和 CE 别名的硬件容器。
   * @param app 负责调用 OnMonitor() 的应用管理器。
   * @param config 射频、Topic、超时和恢复配置；构造后复制保存。
   */
  NRF24L01(LibXR::HardwareContainer& hw, LibXR::ApplicationManager& app,
           const Config& config);

  /** @brief 返回发送请求 Topic，调用方通过其发布 TxRequest。 */
  LibXR::Topic& TxTopic() { return tx_topic_; }
  /** @brief 返回接收帧 Topic，调用方通过其订阅 RxFrame。 */
  LibXR::Topic& RxTopic() { return rx_topic_; }
  /** @brief 返回状态 Topic，调用方通过其订阅 Status。 */
  LibXR::Topic& StatusTopic() { return status_topic_; }
  /** @brief 返回芯片是否已初始化且尚未因硬件错误离线。 */
  [[nodiscard]] bool IsOnline() const { return online_; }
  /** @brief 返回最近一次模块级错误分类。 */
  [[nodiscard]] DriverError LastError() const { return last_error_; }
  /** @brief 轮询接收、发送请求、健康检查、心跳和离线恢复。 */
  void OnMonitor() override;

 private:
  /** @brief NRF24L01 SPI 指令码。所有事务的首字节均为其中一个指令。 */
  enum Command : uint8_t
  {
    R_REGISTER = 0x00,    ///< 读寄存器命令基值，实际命令为 R_REGISTER | reg。
    W_REGISTER = 0x20,    ///< 写寄存器命令基值，实际命令为 W_REGISTER | reg。
    R_RX_PL_WID = 0x60,   ///< 动态载荷模式下读取 RX FIFO 顶部帧宽度。
    R_RX_PAYLOAD = 0x61,  ///< 从 RX FIFO 读取接收 payload。
    W_TX_PAYLOAD = 0xA0,  ///< 写入待发送 payload 到 TX FIFO。
    FLUSH_TX = 0xE1,      ///< 清空 TX FIFO，常用于发送失败后的清理。
    FLUSH_RX = 0xE2,      ///< 清空 RX FIFO，常用于接收宽度异常后的恢复。
    ACTIVATE = 0x50,      ///< 兼容芯片特性解锁命令，配合 0x73 启用 FEATURE 写入。
    NOP = 0xFF            ///< 空操作，用于只读取 STATUS 或填充全双工传输。
  };
  /** @brief 本模块使用的 NRF24L01 寄存器地址。 */
  enum Register : uint8_t
  {
    CONFIG = 0x00,      ///< 工作模式和电源控制；本模块 RX/TX 均保持 PWR_UP。
    EN_AA = 0x01,       ///< 自动应答使能；本模块启用管道 0 自动 ACK。
    EN_RXADDR = 0x02,   ///< 接收管道使能；本模块启用 RX pipe 0。
    SETUP_AW = 0x03,    ///< 地址宽度；本模块使用 5 字节地址。
    SETUP_RETR = 0x04,  ///< 自动重传间隔和次数；影响 MAX_RT 出现时机。
    RF_CH = 0x05,       ///< 射频频道；通信两端必须一致。
    RF_SETUP = 0x06,    ///< 空中速率和发射功率；通信两端速率必须一致。
    STATUS = 0x07,      ///< 中断和发送结果状态；TX_DS 表示成功，MAX_RT 表示失败。
    RX_ADDR_P0 = 0x0A,  ///< 接收管道 0 地址；接收端必须匹配发送端 TX_ADDR。
    TX_ADDR = 0x10,     ///< 发送地址；发送端使用它决定目标接收地址。
    RX_PW_P0 = 0x11,    ///< 固定载荷模式下管道 0 接收宽度，默认 32 byte。
    FIFO_STATUS = 0x17, ///< TX/RX FIFO 状态，用于判断 RX FIFO 是否为空。
    DYNPD = 0x1C,       ///< 动态载荷管道使能；DYNAMIC 模式下启用 pipe 0。
    FEATURE = 0x1D      ///< 扩展特性寄存器；DYNAMIC 模式下启用 EN_DPL。
  };
  static constexpr uint8_t STATUS_MAX_RT = 0x10;  ///< 达到最大自动重传次数。
  static constexpr uint8_t STATUS_TX_DS = 0x20;   ///< 一帧发送完成。
  static constexpr uint8_t STATUS_RX_DR = 0x40;   ///< 接收 FIFO 中有新数据。
  static constexpr uint8_t FIFO_RX_EMPTY = 0x01;  ///< 接收 FIFO 为空。
  static constexpr uint8_t CONFIG_BASE = 0x08;    ///< CRC 开启、1-byte CRC 的基础配置。

  /**
   * @brief 执行一次 CSN 包围的 SPI 全双工事务。
   * @param command 首字节指令。
   * @param write 指令后的发送数据。
   * @param read 指令后的接收数据。
   * @param chip_status 可选返回首字节 STATUS。
   */
  LibXR::ErrorCode Transfer(uint8_t command, LibXR::ConstRawData write,
                            LibXR::RawData read, uint8_t* chip_status = nullptr);
  /// 写单字节寄存器。
  LibXR::ErrorCode WriteRegister(uint8_t reg, uint8_t value)
  {
    return Transfer(W_REGISTER | reg, {&value, 1}, {});
  }
  /// 连续写寄存器或多字节地址。
  LibXR::ErrorCode WriteRegisters(uint8_t reg, LibXR::ConstRawData data)
  {
    return Transfer(W_REGISTER | reg, data, {});
  }
  /// 读单字节寄存器。
  LibXR::ErrorCode ReadRegister(uint8_t reg, uint8_t& value)
  {
    return Transfer(R_REGISTER | reg, {}, {&value, 1});
  }
  /// 连续读取寄存器或多字节地址。
  LibXR::ErrorCode ReadRegisters(uint8_t reg, LibXR::RawData data)
  {
    return Transfer(R_REGISTER | reg, {}, data);
  }
  /// 执行无载荷指令，例如 FLUSH_TX、FLUSH_RX。
  LibXR::ErrorCode CommandOnly(uint8_t command) { return Transfer(command, {}, {}); }
  /// 配置全部寄存器、地址和载荷模式，验证后进入 RX。
  bool Initialize();
  /// 配置固定/动态载荷功能，必要时执行 ACTIVATE 0x73。
  bool ConfigurePayloadMode();
  /// 回读关键寄存器与地址，检查芯片配置是否仍与 Config 一致。
  LibXR::ErrorCode ValidateConfiguration(uint8_t expected_config = CONFIG_BASE | 0x03);
  /// 计算覆盖自动重传预算的实际发送超时，单位 ms。
  uint32_t EffectiveTxTimeoutMs() const
  {
    uint32_t delay = config_.retransmit_delay_us;
    if (delay < 250U) delay = 250U;
    if (delay > 4000U) delay = 4000U;
    const uint32_t count =
        config_.retransmit_count > 15 ? 15 : config_.retransmit_count;
    const uint32_t required =
        (delay * count + 2000U * (count + 1U) + 2000U + 999U) / 1000U;
    return config_.tx_timeout_ms > required ? config_.tx_timeout_ms : required;
  }
  /// 写 RX 配置并拉高 CE，使芯片进入持续接收状态。
  bool EnterRx();
  /// 写 TX 配置并产生满足芯片要求的 CE 发送脉冲。
  bool EnterTx();
  /// 每轮最多从 RX FIFO 取出并发布一帧。
  bool PollReceive();
  /// 从异步订阅者取出一个发送请求并处理。
  bool ProcessTxRequest();
  /// 执行单帧发送、结果轮询、清理并恢复 RX。
  void Send(const TxRequest& request);
  /// 发布当前事件、错误和累计统计的不可变状态快照。
  void PublishStatus(Event event, DriverError error = DriverError::NONE,
                     LibXR::ErrorCode libxr_error = LibXR::ErrorCode::OK,
                     uint8_t chip_status = 0, uint32_t request_id = 0);
  /// 将模块置为离线并发布初始化失败状态。
  void MarkOffline(DriverError error, LibXR::ErrorCode libxr_error,
                   uint8_t chip_status = 0);
  /// 将发送过程中的硬错误记为失败并置模块离线。
  void MarkTxOffline(const TxRequest& request, DriverError error,
                     LibXR::ErrorCode libxr_error, uint8_t chip_status = 0);
  /// 排除浮空总线 0xFF 和不可能同时出现的 TX_DS/MAX_RT 组合。
  bool ValidStatus(uint8_t status) const;
  /// 根据速率与功率枚举生成 RF_SETUP 寄存器值。
  uint8_t BuildRfSetup() const
  {
    uint8_t value = static_cast<uint8_t>(config_.output_power) << 1U;
    if (config_.data_rate == DataRate::MBPS_2) value |= 0x08;
    if (config_.data_rate == DataRate::KBPS_250) value |= 0x20;
    return value;
  }
  /// 将重传间隔和次数钳制到芯片字段范围后生成 SETUP_RETR。
  uint8_t BuildRetransmit() const
  {
    uint32_t delay = config_.retransmit_delay_us;
    if (delay < 250U) delay = 250U;
    if (delay > 4000U) delay = 4000U;
    const uint8_t ard = static_cast<uint8_t>(((delay + 249U) / 250U) - 1U);
    const uint8_t count =
        config_.retransmit_count > 15 ? 15 : config_.retransmit_count;
    return static_cast<uint8_t>((ard << 4U) | count);
  }

  Config config_;  ///< 构造时复制的运行配置。
  /// 硬件依赖：SPI 总线、低有效 CSN 和模式控制 CE。
  LibXR::SPI* spi_ = nullptr;
  LibXR::GPIO* csn_ = nullptr;
  LibXR::GPIO* ce_ = nullptr;
  /// Topic 通道和发送请求的单槽异步订阅者。
  LibXR::Topic tx_topic_;
  LibXR::Topic rx_topic_;
  LibXR::Topic status_topic_;
  LibXR::Topic::ASyncSubscriber<TxRequest> tx_subscriber_;
  /// SPI 同步操作对象及命令+最大载荷的 33-byte 双向缓冲区。
  LibXR::Semaphore spi_semaphore_;
  LibXR::SPI::OperationRW spi_operation_;
  std::array<uint8_t, 33> tx_buffer_ = {};
  std::array<uint8_t, 33> rx_buffer_ = {};
  /// 在线状态、最近错误和累计收发统计。
  bool online_ = false;
  DriverError last_error_ = DriverError::NONE;
  uint32_t consecutive_errors_ = 0;
  uint32_t tx_success_ = 0;
  uint32_t tx_failed_ = 0;
  uint32_t rx_count_ = 0;
  uint32_t rx_sequence_ = 0;
  uint32_t status_sequence_ = 0;
  /// 三类周期任务最近执行时间，使用无符号差值处理计时器回绕。
  uint32_t last_recovery_ms_ = 0;
  uint32_t last_heartbeat_ms_ = 0;
  uint32_t last_health_check_ms_ = 0;
};
