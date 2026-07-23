# NRF24L01

NRF24L01 是一个由模块线程独占 SPI/GPIO 的 LibXR 无线收发模块。构造器查找
硬件、创建 Topic、注册模块并在最后启动线程；SPI/GPIO 配置、芯片初始化和恢复
均在线程内完成。`ApplicationManager::MonitorAll()` 只调用空的 `OnMonitor()`，
不会推进无线状态机。

## XRobot 参数

MANIFEST 和 `User/xrobot.yaml` 直接暴露以下参数，不使用 `Config{}`：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `tx_address` / `rx_address` | `[0x11,0x22,0x33,0x44,0x55]` | 5 字节发送/接收地址 |
| `rf_channel` | `2` | 2400 MHz + 频道号 |
| `data_rate` | `MBPS_2` | 250 kbps、1 Mbps 或 2 Mbps |
| `output_power` | `ZERO_DBM` | -18 至 0 dBm |
| `retransmit_delay_us` / `retransmit_count` | `250` / `3` | 自动重传参数 |
| `payload_mode` | `FIXED_32` | 固定 32 byte 或动态载荷 |
| `tx_topic_name` / `rx_topic_name` / `status_topic_name` | `nrf24l01_*` | Topic 名称 |
| `spi_timeout_ms` / `tx_timeout_ms` | `10` / `10` | MCU SPI 与无线发送超时 |
| `recovery_period_ms` | `100` | 离线恢复周期 |
| `heartbeat_period_ms` / `health_check_period_ms` | `1000` / `1000` | 状态与寄存器检查周期 |
| `worker_period_ms` | `1` | 模块线程循环周期 |
| `task_stack_depth` | `1536` | 线程栈字节数 |
| `thread_priority` | `MEDIUM` | LibXR 线程优先级 |

## Topic

| Topic | 类型 | 方向 |
| --- | --- | --- |
| `nrf24l01_tx` | `TxRequest` | 应用到模块 |
| `nrf24l01_rx` | `RxFrame` | 模块到应用 |
| `nrf24l01_status` | `Status` | 模块到应用 |

TX 使用容量为 4 的 `QueuedSubscriber`，消息为定长值语义，并兼容 LibXR 当前的
`LockFreeQueue` 与上游稳定版的 `SPSCQueue`。该 Topic 只允许一个逻辑发布者；
调用方应等待当前 `request_id` 对应的 `TX_SUCCEEDED`、`TX_FAILED`、
`TX_REJECTED` 或 `NOT_READY` 后再发布下一帧，避免超过队列背压边界。模块线程是
SPI、CSN、CE、在线状态及统计字段的唯一写入者。

## 硬件

- SPI：`spi_nrf24l01`，兼容 `spi2`
- CSN：`nrf24l01_csn`，兼容 `spi2_cs`
- CE：`nrf24l01_ce`，兼容 `ce`
- SPI Mode 0、MSB first、最高 10 MHz，不使用 IRQ

修改参数后运行：

```powershell
xrobot_gen_main -c User/xrobot.yaml -o User/xrobot_main.hpp
```
