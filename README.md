# NRF24L01

## 1. 模块作用 / Purpose

`NRF24L01` 是单头文件（`NRF24L01.hpp`）的 2.4 GHz 无线收发模块。模块在构造时创建 TX、RX 和 Status 三个 `LibXR::Topic` 并启动独立工作线程，由工作线程独占 SPI 与 `CSN`/`CE` 引脚完成芯片初始化、周期寄存器校验、离线自动恢复、轮询接收与按需发送。

`NRF24L01` is a header-only (`NRF24L01.hpp`) 2.4 GHz wireless transceiver module. On construction it creates three `LibXR::Topic` channels (TX, RX, and Status) and spawns a dedicated worker thread that exclusively owns the SPI bus and `CSN`/`CE` GPIOs to handle chip initialization, periodic register verification, offline recovery, RX polling, and on-demand TX.

模块实例与传入的 `spi`、`csn`、`ce` 必须在工作线程运行期间保持有效且由本实例独占。工作线程是 SPI、CSN、CE、在线状态及统计计数的唯一写入者；外部线程可通过 `IsOnline()` 和 `LastError()` 原子读取快照。

The module instance and bound `spi`, `csn`, and `ce` references must outlive the worker thread and stay exclusively owned by this instance. The worker thread is the sole writer of SPI, CSN, CE, online state, and counters; other threads may read snapshots atomically through `IsOnline()` and `LastError()`.

## 2. 构造接口 / Constructor

```cpp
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
                               .thread_priority = LibXR::Thread::Priority::MEDIUM});
```

依赖参数（由 BSP 通过 `XR_REGISTER` 提供，无默认值）/ Dependency parameters (provided by the BSP via `XR_REGISTER`, no defaults):

- `spi` (`LibXR::SPI&`)：独占 SPI 总线对象，由模块配置为 SPI Mode 0、上限 10 MHz / Exclusively owned SPI bus configured by the module to SPI Mode 0 up to 10 MHz.
- `csn` (`LibXR::GPIO&`)：低电平有效片选引脚（`CSN`），由模块配置为推挽输出 / Active-low chip-select pin (`CSN`), configured as push-pull output.
- `ce` (`LibXR::GPIO&`)：射频使能引脚（`CE`），由模块配置为推挽输出 / Chip-enable pin (`CE`), configured as push-pull output.

配置参数（`NRF24L01::Param`）/ Configuration parameters (`NRF24L01::Param`):

- `tx_address` / `rx_address`（默认 `{0x11, 0x22, 0x33, 0x44, 0x55}`）：5 字节发送与接收地址 / 5-byte TX and RX radio addresses.
- `rf_channel`（默认 `2`）：射频频道号（`0..125`，对应 `2400 + rf_channel` MHz）/ RF channel index (`0..125`, `2400 + rf_channel` MHz).
- `data_rate`（默认 `MBPS_2`）：空中速率（`KBPS_250`、`MBPS_1`、`MBPS_2`）/ Air data rate.
- `output_power`（默认 `ZERO_DBM`）：发射功率（`NEG_18_DBM`、`NEG_12_DBM`、`NEG_6_DBM`、`ZERO_DBM`）/ RF output power.
- `retransmit_delay_us` / `retransmit_count`（默认 `250` / `3`）：自动重传间隔（微秒，钳位 `250..4000`）与次数（钳位 `0..15`）/ Auto-retransmit delay (`250..4000` us) and retry count (`0..15`).
- `payload_mode`（默认 `FIXED_32`）：固定 32 字节载荷（`FIXED_32`）或动态载荷（`DYNAMIC`）/ Fixed 32-byte or dynamic payload mode.
- `tx_topic_name` / `rx_topic_name` / `status_topic_name`（默认 `"nrf24l01_tx"` / `"nrf24l01_rx"` / `"nrf24l01_status"`）：三个 Topic 名称，必须非空且在实例间唯一 / Topic names, must be non-empty and unique per instance.
- `spi_timeout_ms` / `tx_timeout_ms`（默认 `10` / `10`）：SPI 阻塞传输超时与无线发送最小超时（毫秒，必须大于零）/ SPI transfer timeout and minimum RF TX timeout in ms (must be > 0).
- `recovery_period_ms`（默认 `100`）：离线恢复重试周期（毫秒，必须大于零）/ Offline recovery retry period in ms (must be > 0).
- `heartbeat_period_ms`（默认 `1000`）：在线心跳上报周期（毫秒，`0` 表示关闭）/ Online heartbeat period in ms (`0` disables).
- `health_check_period_ms`（默认 `1000`）：寄存器回读校验周期（毫秒，`0` 按 `1000` 处理）/ Register readback health-check period in ms (`0` defaults to `1000`).
- `worker_period_ms`（默认 `1`）：工作线程轮询间隔（毫秒，必须大于零）/ Worker loop sleep interval in ms (must be > 0).
- `task_stack_depth`（默认 `1536`）：工作线程栈深（字节，必须大于零）/ Worker thread stack depth in bytes (must be > 0).
- `thread_priority`（默认 `LibXR::Thread::Priority::MEDIUM`）：工作线程优先级 / Worker thread priority.

## 3. Topic

| Topic | 方向 / Direction | 类型 / Type | 含义 / Meaning |
| --- | --- | --- | --- |
| `param.tx_topic_name`（默认 `nrf24l01_tx`） | 订阅 / Subscribe | `NRF24L01::TxRequest` | 应用向模块提交的待发送载荷（`request_id`、`length`、`data[32]`）/ Outgoing TX payload submitted by the application |
| `param.rx_topic_name`（默认 `nrf24l01_rx`） | 发布 / Publish | `NRF24L01::RxFrame` | 接收到的无线帧（`sequence`、`length`、`data[32]`）/ Received RF frame |
| `param.status_topic_name`（默认 `nrf24l01_status`） | 发布 / Publish | `NRF24L01::Status` | 初始化、收发结果、错误码、芯片状态与统计计数 / Init, TX/RX results, error codes, chip status, and counters |

`tx_topic` 通过 `LibXR::Topic::Callback` 转发至容量为 4 的 `LibXR::SPSCQueue<TxRequest>`，因此只允许**单一逻辑发布者**向该 Topic 发布请求。调用方应等待当前 `request_id` 对应的 `TX_SUCCEEDED`、`TX_FAILED`、`TX_REJECTED` 或 `NOT_READY` 状态后再发送下一帧，避免队列满导致丢包。`rx_topic` 与 `status_topic` 的回调运行在模块工作线程中，应尽快返回。

`tx_topic` forwards publications through a `LibXR::Topic::Callback` into a 4-slot `LibXR::SPSCQueue<TxRequest>`, so only a **single logical publisher** may publish to it. Callers should wait for `TX_SUCCEEDED`, `TX_FAILED`, `TX_REJECTED`, or `NOT_READY` for the current `request_id` before sending the next frame to avoid queue overflow. Callbacks attached to `rx_topic` and `status_topic` execute in the worker thread and should return promptly.

## 4. 配置示例 / Configuration Example

```yaml
modules:
  - module: FHU-RoboMaster/NRF24L01
    id: nrf24l01_0
    args:
      - spi: spi_nrf24l01
      - csn: nrf24l01_csn
      - ce: nrf24l01_ce
      - param:
          tx_address: '{0x11, 0x22, 0x33, 0x44, 0x55}'
          rx_address: '{0x11, 0x22, 0x33, 0x44, 0x55}'
          rf_channel: 2
          data_rate: NRF24L01::DataRate::MBPS_2
          output_power: NRF24L01::OutputPower::ZERO_DBM
          retransmit_delay_us: 250
          retransmit_count: 3
          payload_mode: NRF24L01::PayloadMode::FIXED_32
          tx_topic_name: "nrf24l01_tx"
          rx_topic_name: "nrf24l01_rx"
          status_topic_name: "nrf24l01_status"
          spi_timeout_ms: 10
          tx_timeout_ms: 10
          recovery_period_ms: 100
          heartbeat_period_ms: 1000
          health_check_period_ms: 1000
          worker_period_ms: 1
          task_stack_depth: 1536
          thread_priority: LibXR::Thread::Priority::MEDIUM
```

## 5. 依赖与硬件 / Dependencies and Hardware

- 依赖 / Dependencies：仅依赖 `LibXR`（`depends: []`）/ `LibXR` only (`depends: []`).
- 硬件要求 / Hardware requirements：
  - BSP 须先完成 LibXR 时间基准（`Timebase`）与线程平台（`PlatformInit`）初始化 / The BSP must initialize LibXR `Timebase` and threading (`PlatformInit`) before constructing `NRF24L01`.
  - BSP 须注册一个独占的 `LibXR::SPI` 以及两路 `LibXR::GPIO`（`CSN`、`CE`），例如 `XR_REGISTER(spi_nrf24l01, LibXR::SPI)`、`XR_REGISTER(nrf24l01_csn, LibXR::GPIO)`、`XR_REGISTER(nrf24l01_ce, LibXR::GPIO)` / The BSP must register one exclusive `LibXR::SPI` and two `LibXR::GPIO` objects (`CSN` and `CE`).
  - SPI 驱动收发缓冲区容量需至少为 33 字节（1 字节命令 + 32 字节最大载荷），满足平台 DMA 内存与缓存对齐要求；芯片运行在 SPI Mode 0、MSB first、最高 10 MHz，不使用 IRQ 引脚 / The SPI driver RX/TX buffers must hold at least 33 bytes (1-byte command + 32-byte payload) and satisfy platform DMA/cache alignment; the chip operates in SPI Mode 0, MSB first, up to 10 MHz, without an IRQ pin.
  - 使用 `xrobot gen` 生成 `User/xrobot_main.hpp`（不要使用已废弃的旧版 `xrobot_gen_main`）/ Generate `User/xrobot_main.hpp` with `xrobot gen`.
