# NRF24L01

## 1. 模块作用 / Purpose

`NRF24L01` 是一个面向 XRobot / LibXR 的单头文件（`NRF24L01.hpp`）2.4 GHz 无线收发模块。模块在构造时创建 TX、RX 和 Status 三个 `LibXR::Topic`，并在独立工作线程中独占 SPI 总线与 `CSN`/`CE` 引脚，完成芯片初始化、周期寄存器校验、离线自动恢复、轮询接收与按需发送。

`NRF24L01` is a header-only (`NRF24L01.hpp`) 2.4 GHz wireless transceiver module for XRobot / LibXR. On construction it creates three `LibXR::Topic` channels (TX, RX, and Status) and spawns a dedicated worker thread with exclusive ownership of the SPI bus and `CSN`/`CE` GPIOs to manage chip initialization, periodic register verification, offline recovery, RX polling, and on-demand TX.

模块实例与绑定的 `spi`、`csn`、`ce` 必须在工作线程运行期间保持有效且由本实例独占。工作线程是 SPI、CSN、CE、在线状态及统计字段的唯一写入者；外部线程可通过 `IsOnline()`、`LastError()` 和 `TxDropped()` 原子读取当前快照。

The module instance and bound `spi`, `csn`, and `ce` references must outlive the worker thread and remain exclusively owned by this instance. The worker thread is the sole writer of SPI, CSN, CE, online state, and counters; other threads may read snapshots atomically through `IsOnline()`, `LastError()`, and `TxDropped()`.

---

## 2. 射频参数与工作模式 / Radio Modes and Runtime Behavior

| 特性 / Feature | 支持范围 / Supported Options | 说明 / Notes |
| --- | --- | --- |
| 工作频段 / RF channel | `rf_channel`: `0..125` | 载波频率 `2400 + rf_channel` MHz / Carrier `2400 + rf_channel` MHz |
| 空中速率 / Air data rate | `KBPS_250` / `MBPS_1` / `MBPS_2` | 对应 `RF_SETUP` 速率位；`KBPS_250` 下自动重传间隔下限钳位至 `500 us` / Encoded into `RF_SETUP`; `KBPS_250` clamps minimum ARD to `500 us` |
| 发射功率 / Output power | `NEG_18_DBM` / `NEG_12_DBM` / `NEG_6_DBM` / `ZERO_DBM` | `-18` 至 `0 dBm` / `-18` to `0 dBm` |
| 载荷模式 / Payload mode | `FIXED_32` / `DYNAMIC` | 固定 32 字节，或 1..32 字节动态载荷（自动支持旧版 `ACTIVATE 0x73`）/ Fixed 32 B or 1..32 B dynamic payload (handles legacy `ACTIVATE 0x73`) |
| CRC 校验 / Hardware CRC | 固定 1 字节 CRC（`EN_CRC = 1`, `CRCO = 0`） | 对端必须匹配 1 字节 CRC，使用 2 字节 CRC 或关闭 CRC 将无法互通 / Peer must match 1-byte CRC; 2-byte or disabled CRC will not interoperate |
| 自动应答与重传 / Auto-ACK & Retries | `EN_AA = 0x01`, Pipe 0, 5 字节地址 | `retransmit_delay_us` 钳位 `250..4000` us（`KBPS_250` 下 `500..4000` us），`retransmit_count` 钳位 `0..15` / Clamped to `250..4000` us (`500..4000` us at `KBPS_250`) and `0..15` retries |
| SPI 接口 / SPI bus | Mode 0 (CPOL=0, CPHA=0), MSB first, `<= 10 MHz` | 轮询收发，不使用 IRQ 引脚；总线时钟 `<= 10 MHz` 时自动回退至驱动支持的最小分频 / Polled in worker thread without IRQ; automatically falls back from `DIV_1` when a backend requires `DIV_2+` |

默认运行时芯片驻留在 PRX 接收态：工作线程每个周期先排空 RX FIFO（单周期最多连续读取 3 帧）并发布 `RxFrame`；随后从 TX 槽池取出一条 `TxRequest`，短暂切换至 PTX 发送并等待 `TX_DS` 或 `MAX_RT`（按对齐后的 `EffectiveTxTimeoutMs()` 计算有效超时），完成后恢复 PRX，再继续执行周期寄存器健康检查与在线心跳。若 SPI 传输失败、芯片 `STATUS` / `FIFO_STATUS` 异常（如保留位异常、MISO 浮空或拉低、`MAX_RT` 与 `TX_DS` 同时置位）或周期寄存器回读不匹配，模块切入离线态并按 `recovery_period_ms` 自动重新初始化。

By default the radio stays in PRX mode. On each loop iteration the worker thread drains the 3-level RX FIFO and publishes any `RxFrame`, pops one `TxRequest`, switches briefly to PTX until `TX_DS`, `MAX_RT`, or the aligned `EffectiveTxTimeoutMs()` expires, returns to PRX, and then runs periodic register health checks and heartbeat reporting. On an SPI error, invalid `STATUS` / `FIFO_STATUS` (such as floating/shorted MISO, invalid reserved bits, or simultaneous `MAX_RT` and `TX_DS`), or register readback mismatch, the module transitions offline and retries initialization every `recovery_period_ms`.

---

## 3. 构造接口 / Constructor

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

### 依赖参数 / Dependencies

- `spi` (`LibXR::SPI&`)：独占 SPI 总线对象，工作线程初始化时配置为 Mode 0、上限 10 MHz。
- `csn` (`LibXR::GPIO&`)：低电平有效片选引脚（`CSN`），配置为无上下拉推挽输出。
- `ce` (`LibXR::GPIO&`)：射频使能引脚（`CE`），配置为无上下拉推挽输出。

- `spi` (`LibXR::SPI&`): Exclusively owned SPI bus, configured by the worker thread to Mode 0 up to 10 MHz.
- `csn` (`LibXR::GPIO&`): Active-low chip-select pin (`CSN`), configured as push-pull output with no pull.
- `ce` (`LibXR::GPIO&`): Chip-enable pin (`CE`), configured as push-pull output with no pull.

### 配置参数 / Configuration (`NRF24L01::Param`)

| 字段 / Field | 默认值 / Default | 说明 / Description |
| --- | --- | --- |
| `tx_address` | `{0x11, 0x22, 0x33, 0x44, 0x55}` | 5 字节发送地址（发送时同时写入 `TX_ADDR` 与 `RX_ADDR_P0` 以接收 Auto-ACK）/ 5-byte TX address (also loaded into `RX_ADDR_P0` during PTX for Auto-ACK) |
| `rx_address` | `{0x11, 0x22, 0x33, 0x44, 0x55}` | 5 字节接收地址（PRX 状态下写入 `RX_ADDR_P0`）/ 5-byte RX address (loaded into `RX_ADDR_P0` in PRX) |
| `rf_channel` | `2` | 射频频道号，须满足 `<= 125` / RF channel index, must be `<= 125` |
| `data_rate` | `DataRate::MBPS_2` | 空中通信速率 / Air data rate |
| `output_power` | `OutputPower::ZERO_DBM` | 发射功率 / RF transmit output power |
| `retransmit_delay_us` | `250` | 自动重传间隔（us，1/2 Mbps 钳位至 `250..4000`，`KBPS_250` 钳位至 `500..4000`）/ Auto-retransmit delay in us (`250..4000` for 1/2 Mbps, `500..4000` for `KBPS_250`) |
| `retransmit_count` | `3` | 自动重传次数（硬件编码钳位至 `0..15`）/ Auto-retransmit count (clamped to `0..15`) |
| `payload_mode` | `PayloadMode::FIXED_32` | 载荷长度模式（固定 32 字节或动态载荷）/ Payload width mode (`FIXED_32` or `DYNAMIC`) |
| `tx_topic_name` | `"nrf24l01_tx"` | 发送请求 Topic 名称，须非空且实例唯一 / TX request Topic name; non-empty and unique per instance |
| `rx_topic_name` | `"nrf24l01_rx"` | 接收帧 Topic 名称，须非空且实例唯一 / RX frame Topic name; non-empty and unique per instance |
| `status_topic_name` | `"nrf24l01_status"` | 状态上报 Topic 名称，须非空且实例唯一 / Status report Topic name; non-empty and unique per instance |
| `spi_timeout_ms` | `10` | SPI 阻塞传输超时（ms），须 `> 0` / SPI blocking transfer timeout (ms), must be `> 0` |
| `tx_timeout_ms` | `10` | 无线发送最小等待超时（ms），须 `> 0` / Minimum RF TX wait timeout (ms), must be `> 0` |
| `recovery_period_ms` | `100` | 离线自动重初始化周期（ms），须 `> 0` / Offline recovery retry period (ms), must be `> 0` |
| `heartbeat_period_ms` | `1000` | 在线心跳发布周期（ms），`0` 表示关闭 / Online heartbeat period (ms); `0` disables |
| `health_check_period_ms` | `1000` | 寄存器回读健康检查周期（ms），`0` 按 `1000` 处理 / Register readback health-check period (ms); `0` defaults to `1000` |
| `worker_period_ms` | `1` | 工作线程休眠周期（ms），须 `> 0` / Worker thread loop sleep period (ms), must be `> 0` |
| `task_stack_depth` | `1536` | 工作线程栈深度（字节），须 `> 0` / Worker thread stack depth (bytes), must be `> 0` |
| `thread_priority` | `LibXR::Thread::Priority::MEDIUM` | 工作线程优先级 / Worker thread priority |

构造函数会通过 `REQUIRE` 校验参数、创建三个 Topic、注册 `tx_topic` 回调并将请求转发至内部 `SlotPool`，最后通过 `thread_.Create<NRF24L01*>()` 启动名为 `"nrf24l01"` 的工作线程；SPI/GPIO 配置与芯片初始化均在工作线程中执行，因此构造过程不会阻塞启动流程。

The constructor validates parameters with `REQUIRE`, creates the three Topics, registers the `tx_topic` callback feeding the internal `SlotPool`, and starts the `"nrf24l01"` worker thread via `thread_.Create<NRF24L01*>()`. SPI/GPIO configuration and chip initialization execute inside the worker thread so construction never blocks startup.

---

## 4. Topic 数据与事件 / Topic Data and Events

| Topic | 方向 / Direction | 类型 / Type | 默认名 / Default | 内容 / Contents |
| --- | --- | --- | --- | --- |
| `tx_topic_name` | Subscribe | `NRF24L01::TxRequest` | `"nrf24l01_tx"` | `request_id`、`length` (`1..32`)、`data[32]` |
| `rx_topic_name` | Publish | `NRF24L01::RxFrame` | `"nrf24l01_rx"` | `sequence`、`length` (`1..32`)、`data[32]` |
| `status_topic_name` | Publish | `NRF24L01::Status` | `"nrf24l01_status"` | `event`、`error`、`libxr_error`、`chip_status`、`request_id`、`online` 及收发统计 / stats |

### 状态事件与错误码 / Status Events and Error Codes

- `NRF24L01::Event`：`INITIALIZED`、`INITIALIZATION_FAILED`、`RX_RECEIVED`、`RX_REJECTED`、`TX_SUCCEEDED`、`TX_FAILED`、`TX_REJECTED`、`NOT_READY`、`HEARTBEAT`。
- `NRF24L01::DriverError`：`NONE`、`INIT_FAILED`、`SPI`、`INVALID_DEVICE_STATUS`、`INVALID_TX_LENGTH`、`INVALID_RX_WIDTH`、`MAX_RETRIES`、`TX_TIMEOUT`、`NOT_READY`。

`tx_topic` 启用了 `multi_publisher = true` 并通过 `LibXR::Topic::Callback` 将发布的数据写入容量为 4（`TX_QUEUE_CAPACITY`）的 `LibXR::SlotPool<TxRequest>`，支持**多个任务线程并发调用 `Publish()`**（受 `Topic` 互斥量串行化保护，不可在中断上下文中调用 `PublishFromCallback()`）。若槽池已满，新请求会被丢弃并累加 `TxDropped()` 计数；需要可靠送达的调用方应按 `request_id` 等待对应的 `TX_SUCCEEDED`、`TX_FAILED`、`TX_REJECTED` 或 `NOT_READY` 事件或监控 `TxDropped()`。`rx_topic` 与 `status_topic` 的订阅回调在工作线程中同步执行，应尽快返回。

`tx_topic` is created with `multi_publisher = true` and forwards publications via `LibXR::Topic::Callback` into a 4-slot (`TX_QUEUE_CAPACITY`) `LibXR::SlotPool<TxRequest>`, supporting **concurrent task-context `Publish()` calls from multiple threads** (serialized by the Topic's internal mutex; do not call `PublishFromCallback()` from an ISR). When the pool is full, incoming requests are dropped and counted by `TxDropped()`; callers requiring reliable delivery should track `TX_SUCCEEDED`, `TX_FAILED`, `TX_REJECTED`, or `NOT_READY` for each `request_id` or monitor `TxDropped()`. Callbacks on `rx_topic` and `status_topic` execute synchronously in the worker thread and should return promptly.

---

## 5. 运行时接口与脱离硬件辅助函数 / Runtime API and Hardware-Free Helpers

外部线程可通过以下成员函数访问 Topic 与状态快照：

External threads can access Topics and atomic status snapshots through:

- `TxTopic()` / `RxTopic()` / `StatusTopic()`：返回三个 `LibXR::Topic&` 引用 / Return references to the three `LibXR::Topic` objects.
- `IsOnline()` / `LastError()` / `TxDropped()`：无锁原子读取在线标志、最近错误码与因槽池满丢弃的发送请求数 / Lock-free atomic reads of online state, latest driver error, and dropped TX request count.

静态 `constexpr` 辅助函数可脱离硬件直接用于寄存器编码校验与单元测试：

Static `constexpr` helpers support hardware-free unit testing and register verification:

```cpp
#include "NRF24L01.hpp"

constexpr uint8_t rf_setup =
    NRF24L01::BuildRfSetup(NRF24L01::DataRate::MBPS_2, NRF24L01::OutputPower::ZERO_DBM);
constexpr uint8_t retr =
    NRF24L01::BuildRetransmit(250, 3, NRF24L01::DataRate::KBPS_250);
constexpr uint32_t timeout_ms =
    NRF24L01::EffectiveTxTimeoutMs(250, 3, 10, NRF24L01::DataRate::KBPS_250);
constexpr bool ok_status = NRF24L01::ValidStatus(0x0E);
```

---

## 6. 配置示例 / Configuration Example

### XRobot 1.0 (`User/xrobot.yaml`)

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

修改配置后在 BSP 根目录运行 `xrobot gen` 重新生成 `User/xrobot_main.hpp`。

After editing the configuration, run `xrobot gen` in the BSP root to regenerate `User/xrobot_main.hpp`.

### 直接 C++ 构造与收发 / Direct C++ Instantiation and Usage

```cpp
#include "NRF24L01.hpp"

static NRF24L01 nrf24l01_0(spi_nrf24l01, nrf24l01_csn, nrf24l01_ce);

// 发送一帧 / Publish one TX request
NRF24L01::TxRequest req{};
req.request_id = 1;
req.length = 4;
req.data = {0xAA, 0x55, 0x01, 0x02};
nrf24l01_0.TxTopic().Publish(req);
```

---

## 7. 依赖与硬件要求 / Dependencies and Hardware Requirements

- **XRobot 模块依赖**：无（`depends: []`）；在 BSP 的 `Modules/modules.yaml` 中建议使用 `FHU-RoboMaster/NRF24L01@same-or-dev`（通过 `xrobot module add FHU-RoboMaster/NRF24L01` 自动写入）。
- **平台范围（`LIBXR_SYSTEM`）**：依赖多线程系统后端（`FreeRTOS`、`ThreadX` 或 `Linux`），**不支持裸机 `LIBXR_SYSTEM=None`**（裸机下 `LibXR::Thread::Create()` 会同步阻塞构造函数）。
- **LibXR 服务依赖**：BSP 必须先初始化 `LibXR::Timebase` 与线程平台（`LibXR::PlatformInit()`），并通过 `XR_REGISTER` 注册一路独占的 `LibXR::SPI` 和两路 `LibXR::GPIO`（`CSN`、`CE`）。
- **SPI 缓冲区与 DMA**：单次 SPI 事务最长 33 字节（1 字节命令 + 32 字节载荷），BSP 的 SPI 驱动收发缓冲区容量不得小于 33 字节，并须位于 DMA 可访问内存且满足缓存对齐与维护要求（如 STM32H7 32 字节对齐）。
- **生命期与多实例约束**：模块实例不可拷贝/移动，须具有静态生命期；部署多个实例时须分别绑定独立的 SPI/GPIO 并配置互异的 `tx_topic_name`、`rx_topic_name`、`status_topic_name`（非法参数在所有构建类型中由 `REQUIRE` 拦截）。
- **电源与射频布线**：NRF24L01 仅支持 3.3 V 供电，发射瞬态电流较大，建议在模块 VCC/GND 就近并联去耦电容（例如 10 uF + 100 nF），并确保收发两端 `rf_channel`、`data_rate`、`payload_mode`、**1 字节 CRC**、**Pipe 0 Auto-ACK** 以及交叉/对称的 `tx_address`/`rx_address` 一致。

- **XRobot module dependencies**: None (`depends: []`). In a BSP's `Modules/modules.yaml`, prefer `FHU-RoboMaster/NRF24L01@same-or-dev` (added automatically by `xrobot module add FHU-RoboMaster/NRF24L01`).
- **Platform scope (`LIBXR_SYSTEM`)**: Requires a multi-threaded system backend (`FreeRTOS`, `ThreadX`, or `Linux`). **Bare-metal `LIBXR_SYSTEM=None` is not supported** (`LibXR::Thread::Create()` blocks synchronously inside the constructor).
- **LibXR runtime dependencies**: The BSP must initialize `LibXR::Timebase` and threading (`LibXR::PlatformInit()`) first, and register one exclusive `LibXR::SPI` and two `LibXR::GPIO` objects (`CSN` and `CE`) with `XR_REGISTER`.
- **SPI buffer and DMA**: Each SPI transaction transfers up to 33 bytes (1-byte command + 32-byte payload). The BSP SPI driver's RX/TX buffers must hold at least 33 bytes in DMA-accessible memory with platform cache alignment (e.g., 32-byte aligned on STM32H7).
- **Lifetime and multi-instance**: The module is non-copyable/non-movable and must have static lifetime. Multiple instances require distinct SPI/GPIO bindings and unique `tx_topic_name`, `rx_topic_name`, and `status_topic_name` values (invalid startup parameters are enforced with `REQUIRE` in every build type).
- **Power and RF pairing**: Power the radio from a clean 3.3 V rail with local decoupling (e.g., 10 uF + 100 nF) for TX current spikes, and ensure both peers match `rf_channel`, `data_rate`, `payload_mode`, **1-byte CRC**, **Pipe 0 Auto-ACK**, and their paired `tx_address`/`rx_address`.

如果无法上线或收发失败，请依次检查：3.3 V 供电与共地、MOSI/MISO/SCK/CSN/CE 接线方向、SPI 驱动缓冲是否 `>= 33` 字节且位于 DMA 内存、通过 `status_topic` 观察 `DriverError`（`SPI` / `INVALID_DEVICE_STATUS` / `MAX_RETRIES`）与 `libxr_error` / `TxDropped()`，以及对端频道、速率、载荷模式、1 字节 CRC、Pipe 0 Auto-ACK 和地址是否一致。

If the radio stays offline or drops packets, check in this order: 3.3 V supply and common ground, MOSI/MISO/SCK/CSN/CE wiring, SPI driver buffer size (`>= 33` bytes) and DMA placement, `DriverError` (`SPI` / `INVALID_DEVICE_STATUS` / `MAX_RETRIES`), `libxr_error`, and `TxDropped()` on `status_topic`, and matching channel, data rate, payload mode, 1-byte CRC, Pipe 0 Auto-ACK, and addresses on the peer.
