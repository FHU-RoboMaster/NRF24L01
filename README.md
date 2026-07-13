# NRF24L01

[![Language](https://img.shields.io/badge/language-C++20-orange.svg)](https://en.cppreference.com/)
[![Framework](https://img.shields.io/badge/Framework-LibXR-green.svg)](https://github.com/Jiu-xiao/libxr)
[![Bus](https://img.shields.io/badge/Bus-SPI-blue.svg)](#硬件需求)
[![Mode](https://img.shields.io/badge/Mode-Polling-informational.svg)](#运行机制)

**NRF24L01** 是一个面向 XRobot 和 LibXR `ApplicationManager` 的轮询式无线收发模块。
模块通过 LibXR `Topic` 收发消息不需要 NRF24L01 IRQ 引脚。

## 模块介绍

模块使用 `LibXR::SPI`、CSN 和 CE GPIO。构造时检查并回读配置，之后由
`OnMonitor()` 执行收发查询、健康检查、心跳和离线恢复。

模块启动发送后立即返回；后续 monitor 每次最多查询一次状态，不忙等 `TX_DS` 或
`MAX_RT`，不会长时间阻塞同一 `ApplicationManager` 中的其他模块。

## 功能特性

- 基于 `LibXR::SPI` 和 `LibXR::GPIO`，与具体 MCU HAL 实现解耦。
- 支持固定 32 字节载荷和 1-32 字节动态载荷。
- 支持 RX pipe 0-5，并在 `RxFrame::pipe` 中报告实际接收管道。
- 支持通过 `TxRequest::require_ack` 为每一帧选择 ACK 或 NOACK。
- 支持接收管道自动应答掩码、自动重传间隔和自动重传次数配置。
- 发送采用非阻塞状态机，能够区分发送成功、最大重传、超时和 SPI 故障。
- 定期回读关键寄存器，通信异常后自动离线并按周期重新初始化。
- 通过三个 Topic 分离发送请求、接收数据和运行状态。

## 硬件需求

### NRF24L01 接线

| NRF24L01 引脚 | MCU 连接    | 说明                                 |
| ------------- | ----------- | ------------------------------------ |
| `VCC`         | 3.3 V 电源  | 不要直接接 5 V；发射瞬间要求电源稳定 |
| `GND`         | GND         | 与 MCU 共地                          |
| `SCK`         | SPI SCK     | SPI Mode 0，MSB first                |
| `MOSI`        | SPI MOSI    | MCU 向 NRF24L01 发送数据             |
| `MISO`        | SPI MISO    | NRF24L01 向 MCU 返回数据和状态       |
| `CSN`         | GPIO/SPI CS | 低电平选中芯片                       |
| `CE`          | GPIO        | 控制 RX 模式和 TX 发射脉冲           |
| `IRQ`         | 可不连接    | 本模块使用轮询，不依赖中断引脚       |

建议在模块 VCC 与 GND 附近放置去耦电容。带 PA/LNA 的高功率模块比普通模块更依赖
稳定电源，供电不足常表现为近距离可用、远距离丢包或发送时频繁 `MAX_RT`。

### LibXR 硬件别名

构造模块前，`HardwareContainer` 必须注册以下对象：

| 类型          | 唯一别名       | 用途              |
| ------------- | -------------- | ----------------- |
| `LibXR::SPI`  | `spi_nrf24l01` | NRF24L01 SPI 总线 |
| `LibXR::GPIO` | `nrf24l01_csn` | 低有效片选 CSN    |
| `LibXR::GPIO` | `nrf24l01_ce`  | 收发使能 CE       |

这些唯一别名由板级入口注册，NRF24L01 模块只按名称查找硬件对象，SPI 使用 Mode 0、MSB first，模块将总线频率限制在不高于 10 MHz。

### SPI2 缓冲区配置

本项目在 `User/libxr_config.yaml` 中为 SPI2 使用以下配置：

```yaml
SPI:
  spi2:
    tx_buffer_size: 72
    rx_buffer_size: 72
    dma_section: ''
    dma_enable_min_size: 3
```

| 参数                  | 当前值 | 作用和长度要求                                           |
| --------------------- | -----: | -------------------------------------------------------- |
| `tx_buffer_size`      |   `72` | SPI2 DMA 发送暂存区容量，必须不小于单次 SPI 事务长度     |
| `rx_buffer_size`      |   `72` | SPI2 DMA 接收暂存区容量，必须不小于单次 SPI 事务长度     |
| `dma_section`         |   `''` | 不指定自定义链接段，生成普通静态缓冲区                   |
| `dma_enable_min_size` |    `3` | 事务长度大于 3 字节时使用 DMA，1-3 字节使用 HAL 轮询传输 |

NRF24L01 的最大载荷为 32 字节。驱动在载荷前增加 1 字节 SPI 命令，因此最大事务为：

```text
1 byte command + 32 byte payload = 33 bytes
```

所以 `tx_buffer_size` 和 `rx_buffer_size` 都必须至少为 33。当前配置为 72 字节，
能够完整容纳最大事务，并保留 39 字节余量。LibXR `STM32SPI::ReadAndWrite()` 会取
读写长度中的较大值，并在事务长度超过任一缓冲区容量时触发断言。

## 运行机制

```text
构造
  |
  v
参数检查 -> 初始化寄存器 -> 回读验证 -> RX 模式
  |                                      |
  | 参数非法                             | 收到 TxRequest
  v                                      v
INVALID_CONFIG                    启动 TX 并立即返回
不自动重试                               |
                                         v
                              每轮查询一次 STATUS
                                |        |       |
                              TX_DS    MAX_RT   超时
                                |        |       |
                                +--------+-------+
                                         |
                             恢复 RX 地址、掩码和模式
```

TX 等待期间暂停 RX 读取和健康检查。发送完成、达到最大重传或有限超时后，模块清理
状态位和必要的 TX FIFO，并恢复构造配置中的 RX pipe 地址及工作模式。

`TX_DS` 一旦出现，本次请求就固定为成功。后续清理失败仍发布
`TX_SUCCEEDED/SPI/online=false` 并进入恢复，上层不得重发已确认请求。

接收轮询在一个 `FIFO_STATUS` 事务中取得 STATUS/pipe。载荷读出后即使清除
`RX_DR` 失败也会发布为 `RX_RECEIVED/SPI/online=false`，避免二次丢帧。

## 构造方式

```cpp
// 使用全部默认参数。
NRF24L01 radio(hardware, app_manager);

// 使用自定义参数。Config 在构造时复制，运行中不重新读取原对象。
NRF24L01::Config config;
config.rf_channel = 40;
config.payload_mode = NRF24L01::PayloadMode::DYNAMIC;
NRF24L01 radio_custom(hardware, app_manager, config);
```

## Config 参数参考

`NRF24L01::Config` 共有 20 个字段。非法频道/枚举、空或重复 Topic、无效 pipe 掩码、
启用地址重复或 `spi_timeout_ms=0` 会产生 `INVALID_CONFIG`；Topic 必须非空且两两不同。

| 参数                     | 类型                | 默认值              | 可选范围或选项                                      | 作用                                                                              |
| ------------------------ | ------------------- | ------------------- | --------------------------------------------------- | --------------------------------------------------------------------------------- |
| `tx_address`             | `array<uint8_t, 5>` | `11 22 33 44 55`    | 任意 5 字节地址                                     | 发送目标地址，写入 `TX_ADDR`；ACK 发送期间也临时写入 `RX_ADDR_P0`                 |
| `rx_address`             | `array<uint8_t, 5>` | `11 22 33 44 55`    | 任意 5 字节地址                                     | RX pipe 0 的常态接收地址，发送结束后恢复                                          |
| `rf_channel`             | `uint8_t`           | `2`                 | `0-125`                                             | 射频频道，频率为 `2400 + rf_channel` MHz                                          |
| `data_rate`              | `DataRate`          | `MBPS_2`            | `KBPS_250`、`MBPS_1`、`MBPS_2`                      | 空中数据速率，通信双方必须一致                                                    |
| `output_power`           | `OutputPower`       | `ZERO_DBM`          | `NEG_18_DBM`、`NEG_12_DBM`、`NEG_6_DBM`、`ZERO_DBM` | 发射功率，数值越高通常距离越远、供电压力也越大                                    |
| `retransmit_delay_us`    | `uint16_t`          | `250`               | 实际钳制为 `250-4000 us`，按 250 us 档位向上取整    | ACK 未返回时，两次发射尝试之间的等待时间                                          |
| `retransmit_count`       | `uint8_t`           | `3`                 | 实际钳制为 `0-15`                                   | ACK 发送的自动重发次数；总尝试次数最多为 `1 + retransmit_count`                   |
| `payload_mode`           | `PayloadMode`       | `FIXED_32`          | `FIXED_32`、`DYNAMIC`                               | 选择固定 32 字节或动态 1-32 字节载荷                                              |
| `tx_topic_name`          | `const char*`       | `"nrf24l01_tx"`     | 非空字符串                                          | `TxRequest` 发送请求 Topic 名称                                                   |
| `rx_topic_name`          | `const char*`       | `"nrf24l01_rx"`     | 非空字符串                                          | `RxFrame` 接收数据 Topic 名称                                                     |
| `status_topic_name`      | `const char*`       | `"nrf24l01_status"` | 非空字符串                                          | `Status` 状态 Topic 名称                                                          |
| `spi_timeout_ms`         | `uint32_t`          | `10`                | 必须大于 `0`                                        | 单次 MCU 与 NRF24L01 SPI 事务的 LibXR 超时，不是无线发送超时                      |
| `tx_timeout_ms`          | `uint32_t`          | `10`                | `0` 及以上                                          | 软件等待 `TX_DS/MAX_RT` 的基础超时；ACK 模式不会短于重传预算，NOACK 模式最短 2 ms |
| `recovery_period_ms`     | `uint32_t`          | `100`               | `0` 及以上                                          | 运行期通信失败离线后，再次初始化的最小间隔；`0` 表示下个 monitor 周期即可重试     |
| `heartbeat_period_ms`    | `uint32_t`          | `1000`              | `0` 及以上                                          | 周期发布 `HEARTBEAT` 状态；`0` 表示禁用心跳                                       |
| `health_check_period_ms` | `uint32_t`          | `1000`              | `0` 及以上                                          | 回读关键寄存器的周期；`0` 按 1000 ms 处理，不表示禁用                             |
| `enabled_rx_pipes`       | `uint8_t`           | `0x01`              | 低 6 bit，`0x00-0x3F`                               | 分别启用 RX pipe 0-5；`0` 可用于纯发送节点                                        |
| `auto_ack_rx_pipes`      | `uint8_t`           | `0x01`              | 低 6 bit，且必须是 `enabled_rx_pipes` 的子集        | 指定哪些接收 pipe 自动返回 ACK                                                    |
| `rx_pipe1_address`       | `array<uint8_t, 5>` | `11 22 33 44 55`    | 任意 5 字节地址                                     | RX pipe 1 的完整地址，同时提供 pipe 2-5 共享的高 4 字节                           |
| `rx_pipe2_5_lsb`         | `array<uint8_t, 4>` | `C2 C3 C4 C5`       | 每项为 `0x00-0xFF`                                  | 依次设置 RX pipe 2、3、4、5 各自的最低地址字节                                    |

### 射频频道、速率和功率

频道对应频率：

```text
工作频率 = 2400 MHz + rf_channel
```

例如 `rf_channel: 2` 对应 2402 MHz，`rf_channel: 40` 对应 2440 MHz。通信双方的
频道和数据速率必须相同。输出功率可以不同，但收发两端仍需保证信号强度和供电稳定。

| `DataRate` | 空中速率 | 特点                                           |
| ---------- | -------- | ---------------------------------------------- |
| `KBPS_250` | 250 kbps | 速率最低，通常接收灵敏度较好，空中占用时间更长 |
| `MBPS_1`   | 1 Mbps   | 速率和可靠性的折中                             |
| `MBPS_2`   | 2 Mbps   | 默认值，空中占用时间短，对信号质量要求更高     |

| `OutputPower` | 发射功率 |
| ------------- | -------- |
| `NEG_18_DBM`  | -18 dBm  |
| `NEG_12_DBM`  | -12 dBm  |
| `NEG_6_DBM`   | -6 dBm   |
| `ZERO_DBM`    | 0 dBm    |

### 固定载荷和动态载荷

| 模式       | 发送行为                              | 接收行为                      | 适用场景                     |
| ---------- | ------------------------------------- | ----------------------------- | ---------------------------- |
| `FIXED_32` | 始终发送 32 字节，`length` 之后补零   | 启用 pipe 的接收宽度固定为 32 | 协议始终使用定长数据帧       |
| `DYNAMIC`  | 按 `TxRequest::length` 发送 1-32 字节 | 从芯片读取实际长度            | 多种短消息、减少空中占用时间 |

通信双方必须使用相同的载荷模式。动态模式接收到 `0` 或大于 `32` 的非法宽度时，
模块清空 RX FIFO，并发布 `RX_REJECTED/INVALID_RX_WIDTH`。

初始化时模块会写入并回读 `FEATURE`。若第一次写入未生效，只执行一次
`ACTIVATE 0x73` 后重试，仍不一致则初始化失败。

### RX pipe 与地址

`enabled_rx_pipes` 和 `auto_ack_rx_pipes` 使用位掩码：

| bit   |   数值 | 对应管道 |
| ----- | -----: | -------- |
| bit 0 | `0x01` | pipe 0   |
| bit 1 | `0x02` | pipe 1   |
| bit 2 | `0x04` | pipe 2   |
| bit 3 | `0x08` | pipe 3   |
| bit 4 | `0x10` | pipe 4   |
| bit 5 | `0x20` | pipe 5   |

例如：

```yaml
enabled_rx_pipes: 0x0B   # 0b001011，启用 pipe 0、1、3
auto_ack_rx_pipes: 0x03  # 0b000011，仅 pipe 0、1 自动应答
```

pipe 0 和 pipe 1 各自拥有完整 5 字节地址。受 NRF24L01 硬件限制，pipe 2-5 只保存
一个独立低字节，其余 4 字节与 pipe 1 共用。对于默认地址：

```yaml
rx_pipe1_address: [0x11, 0x22, 0x33, 0x44, 0x55]
rx_pipe2_5_lsb: [0xC2, 0xC3, 0xC4, 0xC5]
```

各管道的有效地址为：

| 管道   | 有效地址                         |
| ------ | -------------------------------- |
| pipe 0 | `rx_address`                     |
| pipe 1 | `[0x11, 0x22, 0x33, 0x44, 0x55]` |
| pipe 2 | `[0xC2, 0x22, 0x33, 0x44, 0x55]` |
| pipe 3 | `[0xC3, 0x22, 0x33, 0x44, 0x55]` |
| pipe 4 | `[0xC4, 0x22, 0x33, 0x44, 0x55]` |
| pipe 5 | `[0xC5, 0x22, 0x33, 0x44, 0x55]` |

发送端的 `tx_address` 必须与接收端目标 pipe 的有效地址一致。即使 pipe 1 未启用，
pipe 2-5 仍然使用 `rx_pipe1_address` 中保存的共享高 4 字节。

### ACK 与自动重传

接收端通过 `auto_ack_rx_pipes` 决定哪些 pipe 返回 ACK。发送端通过每个请求的
`require_ack` 决定本帧是否等待 ACK：

- `require_ack=true`：使用 `W_TX_PAYLOAD`。驱动临时启用 pipe 0 并把
  `RX_ADDR_P0` 设置成 `tx_address`，用于接收对端 ACK。
- `require_ack=false`：使用 `W_TX_PAYLOAD_NOACK`，不等待对端 ACK，也不执行
  NRF24L01 自动重传。

`retransmit_count: 3` 表示首次发送后最多再重发 3 次，总尝试次数最多为 4 次。
`retransmit_count: 0` 表示只发送一次。实际 ACK 发送超时会取
`tx_timeout_ms` 与自动重传预算中的较大值，避免重传尚未结束就被软件提前判定超时。
预算使用 `SETUP_RETR` 的 250 us 档位，例如 `251 us` 按 `500 us` 计算。

## XRobot 配置示例

下面的配置列出了全部 20 个字段，可直接放入 `User/xrobot.yaml` 的 `modules`：

```yaml
- id: NRF24L01_0
  name: NRF24L01
  constructor_args:
    config:
      tx_address: [0x11, 0x22, 0x33, 0x44, 0x55]
      rx_address: [0x11, 0x22, 0x33, 0x44, 0x55]
      rf_channel: 2
      data_rate: NRF24L01::DataRate::MBPS_2
      output_power: NRF24L01::OutputPower::ZERO_DBM
      retransmit_delay_us: 250
      retransmit_count: 3
      payload_mode: NRF24L01::PayloadMode::FIXED_32
      tx_topic_name: nrf24l01_tx
      rx_topic_name: nrf24l01_rx
      status_topic_name: nrf24l01_status
      spi_timeout_ms: 10
      tx_timeout_ms: 10
      recovery_period_ms: 100
      heartbeat_period_ms: 1000
      health_check_period_ms: 1000
      enabled_rx_pipes: 0x01
      auto_ack_rx_pipes: 0x01
      rx_pipe1_address: [0x11, 0x22, 0x33, 0x44, 0x55]
      rx_pipe2_5_lsb: [0xC2, 0xC3, 0xC4, 0xC5]
```

轮询式无线状态机建议使用 1 ms 应用调度周期：

```yaml
global_settings:
  monitor_sleep_ms: 1
```

修改 YAML 后应使用 `xrobot_gen_main` 重新生成 `User/xrobot_main.hpp`，不要手工维护
生成文件。

## Topic 与 API 参考

### Topic

| 默认 Topic        | 消息类型              | 方向         | 作用                             |
| ----------------- | --------------------- | ------------ | -------------------------------- |
| `nrf24l01_tx`     | `NRF24L01::TxRequest` | 应用 -> 模块 | 提交一帧发送请求                 |
| `nrf24l01_rx`     | `NRF24L01::RxFrame`   | 模块 -> 应用 | 发布接收到的数据和 pipe 编号     |
| `nrf24l01_status` | `NRF24L01::Status`    | 模块 -> 应用 | 发布初始化、收发、错误和心跳状态 |

### TxRequest

```cpp
struct TxRequest {
  uint32_t request_id = 0;          // 调用方分配，用于关联发送结果。
  uint8_t length = 0;               // 有效长度，必须为 1-32。
  std::array<uint8_t, 32> data{};   // 待发送数据，默认清零。
  bool require_ack = true;          // true 等待 ACK，false 使用 NOACK。
};
```

TX Topic 是单槽请求语义。发布请求后，应等待相同 `request_id` 的
`TX_SUCCEEDED`、`TX_FAILED`、`TX_REJECTED` 或 `NOT_READY`，再发布下一帧。

### RxFrame

```cpp
struct RxFrame {
  uint32_t sequence = 0;            // 成功接收帧递增序号。
  uint8_t length = 0;               // 有效载荷长度。
  std::array<uint8_t, 32> data{};   // 接收数据。
  uint8_t pipe = 0;                 // 实际接收管道，范围 0-5。
};
```

### Status

```cpp
struct Status {
  Event event = Event::HEARTBEAT;
  DriverError error = DriverError::NONE;
  LibXR::ErrorCode libxr_error = LibXR::ErrorCode::OK;
  uint8_t chip_status = 0;
  uint32_t request_id = 0;
  bool online = false;
  uint32_t consecutive_errors = 0;
  uint32_t tx_success = 0;
  uint32_t tx_failed = 0;
  uint32_t rx_count = 0;
  uint32_t sequence = 0;
};
```

`DriverError` 表示模块级错误分类，`libxr_error` 保存底层 SPI/状态错误，
`chip_status` 保存 NRF24L01 STATUS 字节。排障时应同时查看三个字段。

事件表示无线业务结果，错误字段表示后处理结果：`TX_SUCCEEDED/SPI/online=false`
表示发送成功但恢复失败；`RX_RECEIVED/SPI/online=false` 表示帧已发布但清理失败。

### 公共方法

| 方法            | 作用                                                             |
| --------------- | ---------------------------------------------------------------- |
| `TxTopic()`     | 返回发送请求 Topic                                               |
| `RxTopic()`     | 返回接收帧 Topic                                                 |
| `StatusTopic()` | 返回状态 Topic                                                   |
| `IsOnline()`    | 返回芯片是否已初始化并保持在线                                   |
| `LastError()`   | 返回最近一次模块级错误                                           |
| `OnMonitor()`   | 执行一轮收发、恢复、健康检查或心跳，由 `ApplicationManager` 调用 |

## 收发示例

### 发送一帧并选择 ACK

```cpp
NRF24L01::TxRequest request{};
request.request_id = 1;
request.length = 3;
request.data[0] = 0xAA;
request.data[1] = 0x55;
request.data[2] = 0x01;
request.require_ack = true;

radio.TxTopic().Publish(request);
```

不需要 ACK 时只需修改：

```cpp
request.require_ack = false;
```

### 接收数据和发送结果

```cpp
Topic::ASyncSubscriber<NRF24L01::RxFrame> rx_subscriber(radio.RxTopic());
Topic::ASyncSubscriber<NRF24L01::Status> status_subscriber(radio.StatusTopic());
rx_subscriber.StartWaiting();
status_subscriber.StartWaiting();

if (rx_subscriber.Available()) {
  const auto frame = rx_subscriber.GetData();
  // frame.pipe 表示接收管道，frame.data[0..frame.length) 是有效数据。
  rx_subscriber.StartWaiting();
}

if (status_subscriber.Available()) {
  const auto status = status_subscriber.GetData();
  // 使用 status.request_id 与发送请求对应。
  status_subscriber.StartWaiting();
}
```

每次取得异步订阅数据后都要重新调用 `StartWaiting()`，否则订阅者不会等待下一条消息。

## 状态事件与错误

### Event

| 事件                    | 含义                                                   |
| ----------------------- | ------------------------------------------------------ |
| `INITIALIZED`           | 初始化、寄存器配置和回读验证成功                       |
| `INITIALIZATION_FAILED` | 初始化或配置回读失败，模块进入离线恢复流程             |
| `RX_RECEIVED`           | 成功读取并发布一帧接收数据                             |
| `RX_REJECTED`           | 接收数据被拒绝，例如动态载荷宽度非法                   |
| `TX_SUCCEEDED`          | 发送完成，STATUS 出现 `TX_DS`                          |
| `TX_FAILED`             | 达到最大重传、发送超时或发送结果尚未确定时发生通信失败 |
| `TX_REJECTED`           | 发送长度不在 1-32 范围内                               |
| `NOT_READY`             | 模块离线时收到发送请求，该请求不会保留到恢复后         |
| `HEARTBEAT`             | 周期状态快照，不表示发生了新收发动作                   |
| `COMMUNICATION_FAILED`  | 运行期 SPI、芯片状态或寄存器验证失败，模块离线         |

### DriverError

| 错误                    | 含义                                               |
| ----------------------- | -------------------------------------------------- |
| `NONE`                  | 无模块级错误                                       |
| `INIT_FAILED`           | 初始化流程失败                                     |
| `SPI`                   | SPI 事务失败                                       |
| `INVALID_DEVICE_STATUS` | STATUS 为 `0xFF`、结果位组合非法或寄存器回读不一致 |
| `INVALID_TX_LENGTH`     | 发送长度为 0 或大于 32                             |
| `INVALID_RX_WIDTH`      | 动态载荷宽度为 0 或大于 32                         |
| `MAX_RETRIES`           | 达到最大自动重传次数仍未收到 ACK                   |
| `TX_TIMEOUT`            | 等待 `TX_DS/MAX_RT` 超时                           |
| `NOT_READY`             | 模块离线，发送请求未执行                           |
| `INVALID_CONFIG`        | 构造参数非法，不进行自动恢复                       |

## 双机配置原则

设备 A 向设备 B 发送时，至少满足：

```text
A.tx_address == B 的某个已启用 RX pipe 地址
A.rf_channel == B.rf_channel
A.data_rate == B.data_rate
A.payload_mode == B.payload_mode
```

若 `A.require_ack=true`，还必须满足：

```text
B.auto_ack_rx_pipes 包含目标接收 pipe
```

双向通信时，还要反向满足 B 的发送地址与 A 的接收地址对应。最简单的点对点配置是
两端使用相同的 `tx_address`、`rx_address`、频道、速率和载荷模式，并都启用 pipe 0。

## 常见问题排查

| 现象                 | 状态组合                                                    | 优先检查                                                              |
| -------------------- | ----------------------------------------------------------- | --------------------------------------------------------------------- |
| 初始化失败           | `INITIALIZATION_FAILED/INIT_FAILED`                         | 3.3 V 供电、共地、SPI Mode 0、CSN、MISO/MOSI/SCK、SPI 缓冲区长度      |
| 一直收不到 ACK       | `TX_FAILED/MAX_RETRIES/NO_RESPONSE`                         | 对端是否在线并处于 RX、地址、频道、速率、载荷模式、目标 pipe 自动应答 |
| 发送结果长时间不出现 | `TX_FAILED/TX_TIMEOUT/TIMEOUT`                              | CE 接线、SPI 通信、STATUS 是否更新、调度周期是否过长                  |
| 动态载荷被拒绝       | `RX_REJECTED/INVALID_RX_WIDTH`                              | 两端是否都使用 `DYNAMIC`、兼容芯片 FEATURE 是否可写                   |
| 运行一段时间后离线   | `COMMUNICATION_FAILED`，或成功事件同时带 `SPI/online=false` | 电源纹波、SPI DMA/超时、CSN 干扰、芯片是否意外复位                    |
| 只有近距离可通信     | 经常 `MAX_RT`                                               | 天线方向、发射功率、数据速率、电源去耦和 2.4 GHz 干扰                 |
| 接收 pipe 与预期不符 | `RxFrame::pipe` 异常                                        | `enabled_rx_pipes` 掩码、pipe 2-5 共享高 4 字节、发送目标地址         |

`chip_status=0xFF` 通常表示 MISO 浮空、芯片未供电或 SPI 接线错误。`TX_DS` 和
`MAX_RT` 同时出现会被视为非法芯片状态。

## 测试与构建

Fake SPI/GPIO 测试以普通和 `NDEBUG` 目标覆盖动态载荷、FEATURE、多 pipe、ACK/NOACK、
重传/量化超时、收发清理失败、定点故障、Topic 冲突、序号连续性和恢复优先级。

离线后先按 `recovery_period_ms` 重配硬件并初始化，再处理排队请求，避免恢复饥饿。

```bash
cmake -S Modules/NRF24L01/tests -B build/NRF24L01-tests-wsl -G Ninja
cmake --build build/NRF24L01-tests-wsl --target nrf24l01_test
ctest --test-dir build/NRF24L01-tests-wsl --output-on-failure
```

固件构建：

```bash
cmake --preset Debug
cmake --build --preset Debug
```

模块源码位于 `NRF24L01.hpp` 和 `NRF24L01.cpp`。
