# NRF24L01

[![Language](https://img.shields.io/badge/language-C++20-orange.svg)](https://en.cppreference.com/)
[![Framework](https://img.shields.io/badge/Framework-LibXR-green.svg)](https://github.com/Jiu-xiao/libxr)
[![Bus](https://img.shields.io/badge/Bus-SPI-blue.svg)](#硬件需求)
[![Mode](https://img.shields.io/badge/Mode-Worker%20Thread-informational.svg)](#运行机制)

**NRF24L01** 是一个面向 XRobot 和 LibXR `ApplicationManager` 的线程式无线收发模块。
模块通过 LibXR `Topic` 收发消息，不需要连接 NRF24L01 的 IRQ 引脚。

## 模块介绍

模块使用 `LibXR::SPI`、CSN 和 CE GPIO。构造器查找硬件、创建 Topic、注册应用并
启动独立工作线程；SPI/GPIO 配置、芯片初始化、收发、健康检查和离线恢复全部由
该线程执行。

`ApplicationManager::MonitorAll()` 只会调用空的 `OnMonitor()`，不会访问 SPI，也
不会推进无线状态机。发送期间工作线程轮询 `TX_DS` 和 `MAX_RT`，每次轮询主动
`Yield()`；这不会阻塞 `ApplicationManager`，但在本次发送完成前不会处理下一条
无线请求或接收数据。

## 功能特性

- 基于 `LibXR::SPI` 和 `LibXR::GPIO`，与具体 MCU HAL 实现解耦。
- 支持固定 32 字节载荷和 1-32 字节动态载荷。
- 使用 RX pipe 0 接收，发送始终启用 ACK 和 NRF24L01 自动重传。
- 发送请求使用容量为 4 的队列，能够区分成功、最大重传、超时和 SPI 故障。
- 定期回读关键寄存器，通信异常后自动离线并按周期重新初始化。
- 通过三个 Topic 分离发送请求、接收数据和运行状态。
- 在线状态和最近错误通过原子快照提供给其他线程读取。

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

构造模块前，`HardwareContainer` 必须注册以下对象。模块按表中顺序尝试别名：

| 类型          | 首选别名          | 兼容别名  | 用途              |
| ------------- | ----------------- | --------- | ----------------- |
| `LibXR::SPI`  | `spi_nrf24l01`    | `spi2`    | NRF24L01 SPI 总线 |
| `LibXR::GPIO` | `nrf24l01_csn`    | `spi2_cs` | 低有效片选 CSN    |
| `LibXR::GPIO` | `nrf24l01_ce`     | `ce`      | 收发使能 CE       |

模块将 SPI 配置为 Mode 0、MSB first，并把总线频率限制在不高于 10 MHz。内部单次
SPI 事务最大为 33 字节：1 字节命令加 32 字节载荷。板级 SPI 驱动的收发缓冲区必须
能够容纳该长度。

## 运行机制

```text
构造并启动工作线程
        |
        v
配置 SPI/GPIO -> 初始化寄存器 -> 回读验证 -> RX 模式
        |                                  |
        | 失败                             | 每 worker_period_ms 执行一轮
        v                                  v
      离线                    接收一帧 -> 处理一个 TX 请求
        |                                  |
        | recovery_period_ms               v
        +---------------------- 健康检查 -> 心跳
                                           |
                                           | 有 TX 请求
                                           v
                              切换 TX -> 轮询 TX_DS/MAX_RT
                                  | 成功 / 重传耗尽 / 超时
                                  v
                              清理状态并恢复 RX 模式
```

在线时，每轮最多读取一个 RX 载荷并处理一个 TX 请求。若本轮取到了发送请求，健康
检查和心跳顺延到后续循环。离线时，线程优先在恢复周期到达后重新初始化，再处理一
个排队请求；离线请求不会留到恢复成功后发送，而是发布 `NOT_READY`。

发送固定使用 `W_TX_PAYLOAD`，pipe 0 自动应答始终开启。模块会临时将
`RX_ADDR_P0` 改为 `tx_address` 以接收 ACK，发送结束后再恢复为 `rx_address`。

## 构造方式

模块没有运行时 `Config` 对象。C++ 构造器需要显式传入全部参数，通常由 XRobot
根据模块 MANIFEST 和 `User/xrobot.yaml` 自动生成：

```cpp
NRF24L01 radio(
    hardware, app_manager,
    {0x11, 0x22, 0x33, 0x44, 0x55},  // tx_address
    {0x11, 0x22, 0x33, 0x44, 0x55},  // rx_address
    2,                                // rf_channel
    NRF24L01::DataRate::MBPS_2,
    NRF24L01::OutputPower::ZERO_DBM,
    250, 3,
    NRF24L01::PayloadMode::FIXED_32,
    "nrf24l01_tx", "nrf24l01_rx", "nrf24l01_status",
    10, 10, 100, 1000, 1000, 1, 1536,
    LibXR::Thread::Priority::MEDIUM);
```

## 参数参考

模块构造器共有 19 个业务和线程参数。MANIFEST 中的值是 XRobot 生成配置时使用的
默认值；直接调用 C++ 构造器时没有省略参数的重载。

| 参数                     | 类型                      | 默认值              | 可选范围或选项                           | 作用                                                         |
| ------------------------ | ------------------------- | ------------------- | ---------------------------------------- | ------------------------------------------------------------ |
| `tx_address`             | `array<uint8_t, 5>`       | `11 22 33 44 55`    | 任意 5 字节地址                          | 发送目标地址，同时用于接收该目标的 ACK                       |
| `rx_address`             | `array<uint8_t, 5>`       | `11 22 33 44 55`    | 任意 5 字节地址                          | RX pipe 0 的常态接收地址                                     |
| `rf_channel`             | `uint8_t`                 | `2`                 | 应使用 `0-125`                           | 射频频道，频率为 `2400 + rf_channel` MHz                     |
| `data_rate`              | `DataRate`                | `MBPS_2`            | `KBPS_250`、`MBPS_1`、`MBPS_2`           | 空中数据速率，通信双方必须一致                               |
| `output_power`           | `OutputPower`             | `ZERO_DBM`          | `NEG_18_DBM` 到 `ZERO_DBM`               | 发射功率                                                     |
| `retransmit_delay_us`    | `uint16_t`                | `250`               | 实际钳制为 `250-4000 us`，按 250 us 取整 | ACK 未返回时的自动重传间隔                                   |
| `retransmit_count`       | `uint8_t`                 | `3`                 | 实际钳制为 `0-15`                        | 自动重发次数；总尝试次数最多为 `1 + retransmit_count`        |
| `payload_mode`           | `PayloadMode`             | `FIXED_32`          | `FIXED_32`、`DYNAMIC`                    | 选择固定 32 字节或动态 1-32 字节载荷                         |
| `tx_topic_name`          | `const char*`             | `"nrf24l01_tx"`     | 有效 Topic 名称                          | `TxRequest` 发送请求 Topic                                   |
| `rx_topic_name`          | `const char*`             | `"nrf24l01_rx"`     | 有效 Topic 名称                          | `RxFrame` 接收数据 Topic                                     |
| `status_topic_name`      | `const char*`             | `"nrf24l01_status"` | 有效 Topic 名称                          | `Status` 状态 Topic                                          |
| `spi_timeout_ms`         | `uint32_t`                | `10`                | 由底层 SPI 超时语义决定                  | 单次 MCU 与 NRF24L01 SPI 操作超时                             |
| `tx_timeout_ms`          | `uint32_t`                | `10`                | `0` 及以上                              | 等待 `TX_DS/MAX_RT` 的基础超时                               |
| `recovery_period_ms`     | `uint32_t`                | `100`               | `0` 及以上                              | 离线后再次初始化的最小间隔；`0` 表示下一循环即可重试          |
| `heartbeat_period_ms`    | `uint32_t`                | `1000`              | `0` 及以上                              | 周期发布 `HEARTBEAT`；`0` 表示禁用心跳                       |
| `health_check_period_ms` | `uint32_t`                | `1000`              | `0` 及以上                              | 回读关键寄存器的周期；`0` 会按 1000 ms 处理                  |
| `worker_period_ms`       | `uint32_t`                | `1`                 | `0` 及以上                              | 工作线程循环间隔；`0` 会按 1 ms 处理                         |
| `task_stack_depth`       | `size_t`                  | `1536`              | 取决于平台线程实现                       | 无线工作线程栈大小                                           |
| `thread_priority`        | `LibXR::Thread::Priority` | `MEDIUM`            | LibXR 线程优先级                         | 无线工作线程优先级                                           |

当前实现不会主动校验频道、枚举值或 Topic 名称。使用超出芯片范围的值可能导致配置回读
失败或不可预测行为，因此应在生成配置前保证参数有效，三个 Topic 名称也应互不相同。

### 射频频道、速率和功率

```text
工作频率 = 2400 MHz + rf_channel
```

例如 `rf_channel: 2` 对应 2402 MHz，`rf_channel: 40` 对应 2440 MHz。通信双方的
频道和数据速率必须相同。

| `DataRate` | 空中速率 | 特点                                            |
| ---------- | -------- | ----------------------------------------------- |
| `KBPS_250` | 250 kbps | 接收灵敏度通常较好，空中占用时间更长            |
| `MBPS_1`   | 1 Mbps   | 速率和可靠性的折中                              |
| `MBPS_2`   | 2 Mbps   | 默认值，空中占用时间短，对信号和供电要求更高    |

| `OutputPower` | 发射功率 |
| ------------- | -------- |
| `NEG_18_DBM`  | -18 dBm  |
| `NEG_12_DBM`  | -12 dBm  |
| `NEG_6_DBM`   | -6 dBm   |
| `ZERO_DBM`    | 0 dBm    |

### 固定载荷和动态载荷

| 模式       | 发送行为                            | 接收行为                 | 适用场景                     |
| ---------- | ----------------------------------- | ------------------------ | ---------------------------- |
| `FIXED_32` | 始终发送 32 字节，`length` 后补零   | pipe 0 接收宽度固定为 32 | 协议始终使用定长数据帧       |
| `DYNAMIC`  | 按 `TxRequest::length` 发送 1-32 字节 | 从芯片读取实际长度       | 多种短消息、减少空中占用时间 |

通信双方必须使用相同的载荷模式。动态模式接收到 `0` 或大于 `32` 的非法宽度时，
模块清空 RX FIFO，并发布 `RX_REJECTED/INVALID_RX_WIDTH`。

初始化时模块会写入并回读 `FEATURE`。若第一次写入动态载荷配置未生效，只执行一次
`ACTIVATE 0x73` 后重试，仍不一致则初始化失败。

### ACK、自动重传和发送超时

当前实现的 `EN_AA` 和 `EN_RXADDR` 都固定为 pipe 0，所有 `TxRequest` 均要求 ACK，
不支持逐帧 NOACK。`retransmit_count: 3` 表示首次发送后最多再重发 3 次，总尝试
次数最多为 4 次；`retransmit_count: 0` 表示只发送一次。

实际等待时间会取 `tx_timeout_ms` 和按重传间隔、次数及每次发射预算计算出的内部
超时中的较大值，避免 NRF24L01 尚未完成自动重传时被软件提前判定为超时。

## XRobot 配置示例

下面的配置列出了全部 19 个字段，可放入 `User/xrobot.yaml` 的 `modules`：

```yaml
- id: NRF24L01_0
  name: NRF24L01
  constructor_args:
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
    worker_period_ms: 1
    task_stack_depth: 1536
    thread_priority: LibXR::Thread::Priority::MEDIUM
```

修改 YAML 后重新生成 `User/xrobot_main.hpp`，不要手工维护生成文件：

```powershell
xrobot_gen_main -c User/xrobot.yaml -o User/xrobot_main.hpp
```

## Topic 与 API 参考

### Topic

| 默认 Topic        | 消息类型              | 方向         | 作用                             |
| ----------------- | --------------------- | ------------ | -------------------------------- |
| `nrf24l01_tx`     | `NRF24L01::TxRequest` | 应用 -> 模块 | 提交一帧发送请求                 |
| `nrf24l01_rx`     | `NRF24L01::RxFrame`   | 模块 -> 应用 | 发布 pipe 0 接收到的数据         |
| `nrf24l01_status` | `NRF24L01::Status`    | 模块 -> 应用 | 发布初始化、收发、错误和心跳状态 |

### TxRequest

```cpp
struct TxRequest {
  uint32_t request_id = 0;          // 调用方分配，用于关联发送结果。
  uint8_t length = 0;               // 有效长度，必须为 1-32。
  std::array<uint8_t, 32> data{};   // 待发送数据，默认清零。
};
```

TX Topic 使用容量为 4 的 `QueuedSubscriber`。发布请求后，应等待相同 `request_id`
的 `TX_SUCCEEDED`、`TX_FAILED`、`TX_REJECTED` 或 `NOT_READY`，再发布下一帧；这样
既能明确请求结果，也不会超过队列背压边界。该 Topic 应只有一个逻辑发布者。

### RxFrame

```cpp
struct RxFrame {
  uint32_t sequence = 0;            // 成功接收帧的递增序号。
  uint8_t length = 0;               // 有效载荷长度。
  std::array<uint8_t, 32> data{};   // 接收数据。
};
```

当前实现固定接收 pipe 0，因此 `RxFrame` 不包含 pipe 编号。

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

`error` 表示模块级错误分类，`libxr_error` 保存底层 SPI 或状态错误，`chip_status`
保存 NRF24L01 STATUS 字节。排障时应结合三者，不应只根据 `event` 判断原因。

### 公共方法

| 方法            | 作用                                                        |
| --------------- | ----------------------------------------------------------- |
| `TxTopic()`     | 返回发送请求 Topic                                          |
| `RxTopic()`     | 返回接收帧 Topic                                            |
| `StatusTopic()` | 返回状态 Topic                                              |
| `IsOnline()`    | 返回工作线程发布的在线状态原子快照                          |
| `LastError()`   | 返回工作线程发布的最近模块级错误原子快照                    |
| `OnMonitor()`   | 空实现；硬件和状态机由独立线程维护                          |

## 收发示例

### 发送一帧

```cpp
NRF24L01::TxRequest request{};
request.request_id = 1;
request.length = 3;
request.data[0] = 0xAA;
request.data[1] = 0x55;
request.data[2] = 0x01;

radio.TxTopic().Publish(request);
```

### 接收数据和发送结果

```cpp
LibXR::Topic::ASyncSubscriber<NRF24L01::RxFrame> rx_subscriber(
    radio.RxTopic());
LibXR::Topic::ASyncSubscriber<NRF24L01::Status> status_subscriber(
    radio.StatusTopic());

rx_subscriber.StartWaiting();
status_subscriber.StartWaiting();

if (rx_subscriber.Available()) {
  const auto frame = rx_subscriber.GetData();
  // frame.data[0..frame.length) 是有效数据。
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
| `INITIALIZATION_FAILED` | 初始化或运行期通信失败，模块已进入离线恢复流程         |
| `RX_RECEIVED`           | 成功读取并发布一帧接收数据                             |
| `RX_REJECTED`           | 动态载荷宽度非法，接收数据被拒绝                       |
| `TX_SUCCEEDED`          | 发送完成，STATUS 出现 `TX_DS`                          |
| `TX_FAILED`             | 达到最大重传、发送超时，或发送期间发生通信故障         |
| `TX_REJECTED`           | 发送长度不在 1-32 范围内                               |
| `NOT_READY`             | 模块离线时收到发送请求，该请求不会保留到恢复后         |
| `HEARTBEAT`             | 周期状态快照，不表示发生了新收发动作                   |

当前实现使用 `INITIALIZATION_FAILED` 同时报告初始化失败和普通接收/健康检查期间导致的
离线；应结合 `DriverError` 和 `libxr_error` 判断具体阶段。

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

## 双机配置原则

设备 A 向设备 B 发送时，至少满足：

```text
A.tx_address == B.rx_address
A.rf_channel == B.rf_channel
A.data_rate == B.data_rate
A.payload_mode == B.payload_mode
```

当前实现始终要求 ACK，因此 B 必须在线并处于 RX 模式。双向通信时还要满足
`B.tx_address == A.rx_address`。最简单的点对点配置是两端使用相同的发送/接收
地址、频道、速率和载荷模式。

## 常见问题排查

| 现象                 | 状态组合                                          | 优先检查                                                         |
| -------------------- | ------------------------------------------------- | ---------------------------------------------------------------- |
| 初始化失败           | `INITIALIZATION_FAILED/INIT_FAILED`               | 3.3 V 供电、共地、SPI Mode 0、CSN、MISO/MOSI/SCK、SPI 缓冲区长度 |
| 一直收不到 ACK       | `TX_FAILED/MAX_RETRIES/NO_RESPONSE`               | 对端是否在线并处于 RX、地址、频道、速率、载荷模式                |
| 发送结果长时间不出现 | `TX_FAILED/TX_TIMEOUT/TIMEOUT`                    | CE 接线、SPI 通信、STATUS 是否更新、线程调度                      |
| 动态载荷被拒绝       | `RX_REJECTED/INVALID_RX_WIDTH`                    | 两端是否都使用 `DYNAMIC`、兼容芯片 FEATURE 是否可写              |
| 运行一段时间后离线   | `INITIALIZATION_FAILED/SPI` 或状态回读错误        | 电源纹波、SPI DMA/超时、CSN 干扰、芯片是否意外复位               |
| 只有近距离可通信     | 经常 `MAX_RETRIES`                                | 天线方向、发射功率、数据速率、电源去耦和 2.4 GHz 干扰            |
| 请求立即被拒绝       | `TX_REJECTED/INVALID_TX_LENGTH` 或 `NOT_READY`    | `length` 是否为 1-32、模块是否在线                               |

`chip_status=0xFF` 通常表示 MISO 浮空、芯片未供电或 SPI 接线错误。`TX_DS` 和
`MAX_RT` 同时出现会被视为非法芯片状态。

## 构建

模块是头文件实现，源码位于 `NRF24L01.hpp`，`CMakeLists.txt` 将头文件加入 LibXR
目标。模块仓库的 GitHub Actions 会使用 XRobot 工具生成最小工程并执行 CMake 构建。

在本项目中修改参数后先重新生成入口，再使用项目对应工具链构建：

```powershell
xrobot_gen_main -c User/xrobot.yaml -o User/xrobot_main.hpp
cmake -S . -B build
cmake --build build
```
