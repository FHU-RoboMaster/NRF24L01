# NRF24L01

基于 LibXR `ApplicationManager` 的 NRF24L01 轮询模块。模块只通过
`LibXR::SPI` 和两个 `LibXR::GPIO` 操作硬件，不直接调用 STM32 HAL；
芯片收发、离线恢复和 Topic 转发均由 `OnMonitor()` 驱动。

## 硬件注册

构造模块前，需要在同一个 `HardwareContainer` 中注册以下对象：

| 类型 | 首选别名 | 兼容别名 | 用途 |
| --- | --- | --- | --- |
| `LibXR::SPI` | `spi_nrf24l01` | `spi2` | NRF24L01 SPI 总线 |
| `LibXR::GPIO` | `nrf24l01_csn` | `spi2_cs` | 低有效片选 CSN |
| `LibXR::GPIO` | `nrf24l01_ce` | `ce` | 收发使能 CE |

```cpp
HardwareContainer hardware(
    Entry<I2C>{i2c2, {"i2c_jy61p", "imu", "i2c2"}},
    Entry<SPI>{spi2, {"spi_nrf24l01", "spi2"}},
    Entry<GPIO>{SPI2_CS, {"nrf24l01_csn", "spi2_cs"}},
    Entry<GPIO>{CE_, {"nrf24l01_ce", "ce"}});
```

SPI 使用 Mode 0、MSB first，模块将总线频率限制在不高于 10 MHz。单次
NRF24L01 事务最多为 1 字节命令加 32 字节载荷，因此 STM32SPI 的 RX/TX
缓冲区都必须至少为 33 字节。

## 配置与载荷模式

`NRF24L01::Config` 可设置 5 字节收发地址、RF 通道、速率、功率、自动重传、
Topic 名称以及 SPI/发送/恢复/心跳超时。默认地址为
`11 22 33 44 55`，通道为 2，速率为 2 Mbps，功率为 0 dBm，自动重传为
250 us/3 次。

载荷模式在构造时通过 `Config::payload_mode` 选择，运行中不切换：

- `PayloadMode::FIXED_32`：空中始终发送和接收 32 字节。发送请求的
  `length` 仍表示有效输入长度，剩余字节自动补零；接收帧的 `length` 为 32。
- `PayloadMode::DYNAMIC`：启用动态载荷，实际收发长度为 1-32 字节。接收长度
  不在此范围时清空 RX FIFO，并发布 `RX_REJECTED/INVALID_RX_WIDTH`。

通信两端的载荷模式必须完全一致。若发送端使用 `DYNAMIC`，接收端也必须启用
`DYNAMIC`；若接收端保持默认 `FIXED_32`，发送端也应使用 `FIXED_32`。两端
载荷模式不一致时，发送端常见表现是 `TX_FAILED/MAX_RETRIES`，状态中的
`chip_status` 出现 `0x1E`，`libxr_error` 为 `NO_RESPONSE`。

```cpp
NRF24L01::Config config;
config.payload_mode = NRF24L01::PayloadMode::DYNAMIC;
NRF24L01 nrf(hardware, app_manager, config);
```

通信两端必须使用一致的地址、通道、速率、CRC 和载荷模式。本模块仅启用接收
管道 0 与自动应答。

## Topic 契约

默认 Topic 名称如下，均可通过 `Config` 修改：

- `nrf24l01_tx` / `TxRequest`：`request_id`、`length` 和 32 字节 `data`。
- `nrf24l01_rx` / `RxFrame`：递增 `sequence`、有效 `length` 和 32 字节 `data`。
- `nrf24l01_status` / `Status`：`event`、`error`、`libxr_error`、芯片
  `chip_status`、关联 `request_id`、在线状态、连续错误数及 TX/RX 累计计数。

TX Topic 是单槽发送语义：调用方发布一条请求后，应等待同一 `request_id` 的
`TX_SUCCEEDED`、`TX_FAILED`、`TX_REJECTED` 或 `NOT_READY`，再发布下一条。
模块每次 `OnMonitor()` 最多读取一帧并处理一个发送请求。异步订阅者读取后必须
重新调用 `StartWaiting()`，否则后续消息不会进入其本地缓冲区。

## 状态与恢复

- 初始化失败后模块保持离线，默认每 100 ms 在 `OnMonitor()` 中重试。
- 离线期间收到发送请求时立即发布 `NOT_READY`，请求不会跨恢复周期缓存。
- 发送遇到 `MAX_RT` 或有限超时会清理 TX FIFO、恢复 RX 模式，并发布
  `TX_FAILED`；无需复位 MCU 即可继续发送。
- SPI 错误、寄存器校验失败或异常芯片状态会使模块离线，再由恢复周期重新初始化。
- 默认每秒发布一次 `HEARTBEAT`，状态内包含在线标志和累计计数。

## 枚举、命令与寄存器参考

以下说明用于把 Ozone Watch 中的数值、驱动状态和 NRF24L01 数据手册术语对应起来。

### 输出功率

`OutputPower` 映射到 `RF_SETUP.RF_PWR` 字段，用于设置射频发射功率。功率越高，
通信距离通常越远，但瞬时电流和电源纹波压力也越大。

```cpp
enum class OutputPower : uint8_t
{
  NEG_18_DBM,  // -18 dBm，最低功率，适合近距离或降低干扰。
  NEG_12_DBM,  // -12 dBm，低功率档位。
  NEG_6_DBM,   // -6 dBm，中等功率档位。
  ZERO_DBM     // 0 dBm，最高功率，默认配置，供电必须足够稳定。
};
```

### 状态事件

`Event` 表示本次 `Status` 快照由哪类动作触发，可用于判断状态是初始化、收包、
发包结果还是心跳。

```cpp
enum class Event : uint8_t
{
  INITIALIZED,            // 芯片初始化和配置回读通过，模块进入在线状态。
  INITIALIZATION_FAILED,  // 初始化、配置写入或配置回读失败，模块进入离线恢复。
  RX_RECEIVED,            // 成功从 RX FIFO 读取并发布一帧数据。
  RX_REJECTED,            // 接收帧被拒绝，例如动态载荷宽度非法。
  TX_SUCCEEDED,           // 发送完成并收到自动应答，STATUS 中通常有 TX_DS。
  TX_FAILED,              // 发送失败，例如达到最大重传或发送等待超时。
  TX_REJECTED,            // 发送请求参数非法，例如长度为 0 或超过 32 byte。
  NOT_READY,              // 模块离线时收到发送请求，请求被消费但未发射。
  HEARTBEAT               // 周期心跳，只发布当前累计状态，不代表新的收发事件。
};
```

### 驱动错误

`DriverError` 是模块级错误分类；底层 LibXR 错误码同时保存在
`Status::libxr_error` 中，二者需要一起看。

```cpp
enum class DriverError : uint8_t
{
  NONE,                   // 无错误，常见于初始化成功、收包成功或发送成功。
  INIT_FAILED,            // 初始化流程失败，包括寄存器写入、地址配置或回读校验失败。
  SPI,                    // SPI 事务失败，通常需要检查 CSN/SCK/MOSI/MISO/DMA。
  INVALID_DEVICE_STATUS,  // STATUS 字节异常，例如 0xFF 浮空或 TX_DS/MAX_RT 同时置位。
  INVALID_TX_LENGTH,      // TxRequest.length 不在 1-32 范围内。
  INVALID_RX_WIDTH,       // 动态载荷模式下芯片报告的接收宽度为 0 或大于 32。
  MAX_RETRIES,            // STATUS.MAX_RT 置位，已发射但未收到 ACK。
  TX_TIMEOUT,             // 等待 TX_DS/MAX_RT 超时，可能是 CE、状态位或时序问题。
  NOT_READY               // 离线期间收到发送请求，模块没有执行无线发送。
};
```

排查时常见组合：

- `Event::TX_FAILED` + `DriverError::MAX_RETRIES` + `NO_RESPONSE`：发出去了，
  但没有收到 ACK，优先检查对端是否在 RX、地址/频道/速率/载荷模式是否一致。
- `Event::TX_FAILED` + `DriverError::TX_TIMEOUT` + `TIMEOUT`：发送后一直没有
  结果位，优先检查 CE 脚、STATUS 轮询和 SPI 时序。
- `Event::INITIALIZATION_FAILED` + `DriverError::INIT_FAILED`：本机初始化未过，
  优先检查 SPI 接线、CSN、供电和寄存器读回。

### SPI 命令

`Command` 是 NRF24L01 的 SPI 指令首字节。所有事务都以这些命令开始，后面再接
寄存器值、地址或 payload。

```cpp
enum Command : uint8_t
{
  R_REGISTER = 0x00,     // 读寄存器命令基值，实际命令为 R_REGISTER | reg。
  W_REGISTER = 0x20,     // 写寄存器命令基值，实际命令为 W_REGISTER | reg。
  R_RX_PL_WID = 0x60,    // 动态载荷模式下读取 RX FIFO 顶部帧宽度。
  R_RX_PAYLOAD = 0x61,   // 从 RX FIFO 读取接收 payload。
  W_TX_PAYLOAD = 0xA0,   // 写入待发送 payload 到 TX FIFO。
  FLUSH_TX = 0xE1,       // 清空 TX FIFO，常用于发送失败后的清理。
  FLUSH_RX = 0xE2,       // 清空 RX FIFO，常用于接收宽度异常后的恢复。
  ACTIVATE = 0x50,       // 兼容芯片特性解锁命令，配合 0x73 启用 FEATURE 写入。
  NOP = 0xFF             // 空操作，用于只读取 STATUS 或填充全双工传输。
};
```

### 寄存器地址

`Register` 是本模块用到的 NRF24L01 寄存器地址。发送失败时最常看的寄存器是
`STATUS`、`CONFIG`、`RF_CH`、`RF_SETUP`、`SETUP_RETR`、`RX_ADDR_P0` 和
`TX_ADDR`。

```cpp
enum Register : uint8_t
{
  CONFIG = 0x00,      // 工作模式和电源控制；本模块 RX 为 PWR_UP|PRIM_RX，TX 为 PWR_UP。
  EN_AA = 0x01,       // 自动应答使能；本模块启用管道 0 自动 ACK。
  EN_RXADDR = 0x02,   // 接收管道使能；本模块启用 RX pipe 0。
  SETUP_AW = 0x03,    // 地址宽度；本模块使用 5 字节地址。
  SETUP_RETR = 0x04,  // 自动重传间隔和次数；影响 MAX_RT 出现时机。
  RF_CH = 0x05,       // 射频频道；两端必须一致。
  RF_SETUP = 0x06,    // 空中速率和发射功率；两端速率必须一致。
  STATUS = 0x07,      // 中断和发送结果状态；TX_DS 表示成功，MAX_RT 表示重传失败。
  RX_ADDR_P0 = 0x0A,  // 接收管道 0 地址；接收端必须匹配发送端 TX_ADDR。
  TX_ADDR = 0x10,     // 发送地址；发送端使用它决定目标接收地址。
  RX_PW_P0 = 0x11,    // 固定载荷模式下管道 0 接收宽度，默认 32 byte。
  FIFO_STATUS = 0x17, // TX/RX FIFO 状态，用于判断 RX FIFO 是否为空。
  DYNPD = 0x1C,       // 动态载荷管道使能；DYNAMIC 模式下启用 pipe 0。
  FEATURE = 0x1D      // 扩展特性寄存器；DYNAMIC 模式下启用 EN_DPL。
};
```

## 收发示例

```cpp
Topic::ASyncSubscriber<NRF24L01::RxFrame> rx_subscriber(nrf.RxTopic());
Topic::ASyncSubscriber<NRF24L01::Status> status_subscriber(nrf.StatusTopic());
rx_subscriber.StartWaiting();
status_subscriber.StartWaiting();

NRF24L01::TxRequest request{};
request.request_id = 1;
request.length = 3;
request.data[0] = 0xAA;
request.data[1] = 0x55;
request.data[2] = 0x01;
nrf.TxTopic().Publish(request);

while (true) {
  app_manager.MonitorAll();
  if (rx_subscriber.Available()) {
    const auto &frame = rx_subscriber.GetData();
    // 使用 frame.data[0..frame.length)。
    rx_subscriber.StartWaiting();
  }
  if (status_subscriber.Available()) {
    const auto &status = status_subscriber.GetData();
    // 用 status.request_id 关联发送结果。
    status_subscriber.StartWaiting();
  }
  Thread::Sleep(1);
}
```

`User/app_main.cpp` 中的周期发送示例使用固定 8 字节应用帧：

| 偏移 | 长度 | 内容 |
| --- | --- | --- |
| 0-3 | 4 字节 | ASCII `NRF2`，依次为 `0x4E 0x52 0x46 0x32` |
| 4-7 | 4 字节 | `uint32_t` 递增计数，按 little-endian 编码，同时作为 `request_id` |

计数值通过显式移位逐字节写入，不依赖编译主机或 MCU 的原生端序。
