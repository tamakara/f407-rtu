# 系统架构、硬件引脚与调度设计

本文档汇总 `f407-rtu` 的硬件时钟与零冲突引脚拓扑、MCU 四层软件解耦架构、FreeRTOS 任务调度梯队，以及 Linux 用户态 C 边缘网关的并发模型。

---

## 1. 硬件基准与零冲突引脚分配

* **主控**：`STM32F407ZGT6`（LQFP144, Cortex-M4F, 1 MB Flash, 128 KB SRAM + 64 KB CCMRAM）
* **时钟树**：`HSE = 8 MHz` → `PLLM = 8, PLLN = 336, PLLP = 2` → **`SYSCLK = 168 MHz`**（`AHB = 168 MHz`, `APB1 = 42 MHz`, `APB2 = 84 MHz`）
* **硬件复用避冲突关键决策**：
  1. 板载 `LAN8720A` 的 `ETH_MDIO` 物理直连 `PA2`，与默认 `USART2_TX`（RS485）冲突；通过拔掉 `P6/P10` 跳线帽，将 `SP3485` 飞接至 `USART3 (PB10/PB11)`，实现 **CAN + RS485 + Ethernet 全物理零冲突并发**。
  2. 调试口强制采用 **SWD（`PA13/PA14`）**，释放 `PB3/PB4` 给 `SPI1 (RC25Q128)`；初始化时拉高共总线 `NRF24L01` 片选 `PG7`，避免 MISO 串扰。

| 功能模块 | 外设 | 引脚分配 | 关键参数 / 硬件说明 |
|---|---|---|---|
| **非阻塞 CLI 串口** | `USART1` + `DMA2` | `PA9 (TX)`, `PA10 (RX)` | `115200 8N1`，DMA Circular + IDLE 接收，`lwrb` 零拷贝 DMA 发送 |
| **4 路模拟量采集** | `TIM3` + `ADC1` + `DMA2_Stream0` | `PA5 (CH0/AD1)`, `PA6←PF7 (CH1/LS1)`, `IN16 (MCU_T)`, `IN17 (VREFINT)` | `TIM3` 1 kHz TRGO 触发，DMA 乒乓双缓冲（20 ms 帧）；`IN16/17` 采样时间 `480 Cycles` |
| **板载 EEPROM** | `I2C1` | `PB8 (SCL)`, `PB9 (SDA)` | `100 kHz`，板载 `24C02N`（`0x50`, 8B 页写 + ACK 轮询 + 9-SCL 死锁恢复） |
| **板载 SPI Flash** | `SPI1` | `PB3 (SCK)`, `PB4 (MISO)`, `PB5 (MOSI)`, `PB14 (CS)` | `RC25Q128`（16 MB, JEDEC `52 21 18`），`0x00FE0000` 扇区存崩溃黑匣子 |
| **CAN 2.0B 通信** | `CAN1` | `PA11 (RX)`, `PA12 (TX)` | 板载 `TJA1040`（5V 供电, `P9` 短接 `CRX/CTX`, 120 Ω 终端），`500 kbps` 采样点 `85.7%` |
| **RS485 Modbus RTU** | `USART3` + `TIM4` | `PB10 (TX)`, `PB11 (RX)`, `PG8 (DE)` | 飞线 `P6 485T/R ↔ P10 PB10T/11R`，`115200 8N1`，`TIM4` 1.75 ms (3.5T) 硬件切帧 |
| **以太网 Modbus TCP** | `ETH (RMII)` | `PA1/2/7`, `PC1/4/5`, `PG11/13/14`, `PD3 (RST)` | 板载 `LAN8720A`（独立 25 MHz 晶振），静态 IP `192.168.10.2:502`，LwIP 2.1.2 |
| **时基与微秒秒表** | `TIM6` / `TIM2` | 片上定时器 | `TIM6` 作 HAL 时基；`TIM2` 32 位 1 µs 自由运行秒表量化调度抖动 |
| **人机与硬件救援** | `GPIO` | `PF9 (LED0红)`, `PF10 (LED1绿)`, `PF8 (BEEP高有效)`, `PE4/3/2 (KEY0~2)`, `PA0 (WK_UP)` | 100 ms 位运算消抖；上电按 `KEY0` 或 `WK_UP` 强制进 Bootloader 救援壳 |

---

## 2. MCU 四层软件解耦架构

`app/User/` 实行严格单向依赖，避免业务代码与芯片厂商 HAL 绑死：

```mermaid
flowchart TD
    APP["App 层<br/>app_rtos · app_adc · app_cli · app_modbus_tcp · app_modbus_rtu"]
    MW["Middleware 层 (纯标准 C · 严禁 #include HAL)<br/>lwrb · cli_shell · signal_proc · fault_fsm · boot_meta · modbus_core · modbus_reg · modbus_rtu_crc"]
    DRV["Drivers 层 (片外器件驱动 · 仅调 BSP)<br/>drv_i2c_eeprom (24C02N) · drv_spi_flash (RC25Q128)"]
    BSP["BSP 层 (唯一直接访问 HAL / 寄存器)<br/>bsp_io · bsp_uart · bsp_i2c · bsp_spi · bsp_adc · bsp_timer · bsp_wdg · bsp_crash · bsp_can · bsp_rs485"]

    APP --> MW
    APP --> DRV
    APP --> BSP
    DRV --> BSP
```

* **零 HAL 依赖复用价值**：`modbus_core`、`fault_fsm`、`signal_proc`、`boot_meta` 等模块全部通过函数指针钩子（锁钩子 / 写回调 / 通知回调）与 OS/硬件解耦，可零修改迁移至 `GD32` 或 PC 宿主机单测。

---

## 3. FreeRTOS 任务优先级梯队与 IPC 设计

* **内核配置**：CMSIS_V2、`heap_4 = 48 KB`、`configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5`（所有与 FreeRTOS 交互的 DMA/CAN/USART3/TIM4/ETH 中断统一配置为抢占优先级 `6`），开启 `CHECK_FOR_STACK_OVERFLOW = 2` 与 `MALLOC_FAILED_HOOK`。
* **工业安全优先调度梯队**（硬实时采集 > 安全看门狗 > 网络底层收包 > 通信协议 > 交互外壳）：

| 任务名 | 优先级 | 分配栈空间 | 核心职责 | IPC 原语 |
|---|---|---|---|---|
| **`task_acq`** | **32** | 1536 B | 接收 20 ms ADC DMA 半区/全区通知，执行 IIR 滤波 + 两点标定并计量 `max_jitter_us` | `vTaskNotifyGiveFromISR` → `xQueueSend` → `xEventGroupSetBits(bit0)` |
| **`task_fsm`** | **28** | 1536 B | 100 ms 推进四态容错状态机、驱动声光告警、检查三任务签到后喂 2.0 s `IWDG` | `xEventGroupWaitBits(0x7)` + `s_fsm_mutex` |
| `EthIf` *(LwIP)* | 26 | 1536 B | 以太网 MAC DMA 收包投递至 `tcpip_thread` | Binary Semaphore |
| **`task_comm`** | **24** | 1536 B | 消费采集快照、批量原子刷新共享 Modbus 输入寄存器、发送 CAN `0x181/0x182`、轮询 Bus-Off 自恢复 | `xQueueReceive` + `s_mb_mutex` + `xEventGroupSetBits(bit1)` |
| `tcpip_thread` *(LwIP)* | 24 | 2048 B | LwIP TCP/IP 协议栈核心线程 | Mailbox |
| **`task_rtu`** | **18** | 1536 B | 接收 `TIM4` 3.5T 切帧通知，校验 CRC16 并调用共享 `modbus_core`，通过 `TC` 中断切向回发 | `vTaskNotifyGiveFromISR` + `s_mb_mutex` |
| **`task_tcp`** | **16** | 2048 B | 监听 `502` 端口，严格按 7B MBAP 头 `tcp_recv_exact` 防粘包/拆包，调用共享 `modbus_core` | BSD Socket + `s_mb_mutex` |
| **`task_cli`** | **16** | 2560 B | 消费 `USART1` DMA+`lwrb` 字符流，表驱动分发诊断与故障注入命令 | `s_uart_mutex` + `xEventGroupSetBits(bit2)` |

> **关键内核避坑**：`rtos_adc_isr_notify()` 在 ISR 中必须判断 `xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED`（而非 `== taskSCHEDULER_RUNNING`），避免 `LwIP` / `heap_4` 短暂调用 `vTaskSuspendAll()` 期间丢弃 20 ms DMA 通知导致周期毛刺（实测高负荷抖动由 `20,006 µs` 降至 **`13 µs`**）。

---

## 4. Linux 用户态 C 边缘网关架构 (`gateway/`)

纯 C11（`-Wall -Wextra -Wpedantic` 0 警告）实现，部署为 `systemd` 常驻服务（`Restart=always, RestartSec=2`）：

```mermaid
flowchart LR
    T1["采集与控制线程 (pthread #1)<br/>独占 Modbus TCP Socket<br/>周期读 IR[0..17] + 消费下行命令队列"]
    DB[("SQLite3 WAL Outbox<br/>telemetry_outbox<br/>断网持久化 · 按 id ASC 有序存储")]
    T2["MQTT 上报线程 (pthread #2)<br/>Paho MQTT QoS1 同步 PUBACK<br/>LWT 遗嘱 · 订阅 rtu/f407/cmd"]
    CMD["线程安全下行命令队列<br/>pthread_mutex_t"]

    T1 -->|"每 1s 写入遥测 JSON"| DB
    DB -->|"按 id ASC 读取待发记录"| T2
    T2 -->|"PUBACK 确认后按 id 删除"| DB
    T2 -->|"收到 MQTT cmd 回调入队"| CMD
    CMD -->|"统一由主 Socket 写 HR[1]"| T1
```

* **关键工程健壮性**：
  * 启动时 `signal(SIGPIPE, SIG_IGN)`，防止 STM32 突然断开 TCP RST 导致网关进程异常退出；
  * `mb_tcp_client` 使用非阻塞 `connect()` + `select()`（1.5 s 超时），彻底杜绝拔网线时阻塞几十秒；
  * 单线程独占 Modbus TCP Socket，MQTT 下行控制命令通过互斥队列交由采集线程顺序写入 `HR[1]`，杜绝多线程并发读写同一 Socket 引发帧错乱。
