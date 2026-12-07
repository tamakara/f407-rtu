# f407-rtu

基于 **`STM32F407ZGT6`**（Cortex-M4F, 168 MHz）与 **Linux 用户态 C 边缘网关**构建的工业级远程测控终端（RTU），覆盖 4 通道高速模拟量采集与滤波标定、工业多总线并发通信（`CAN 2.0B` / `RS485 Modbus RTU` / `LwIP Modbus TCP`）、高可靠容错维护（四态状态机 / 联合看门狗 / `HardFault` 黑匣子 / 独立 A/B Bootloader 断电回滚）及端-边-云 MQTT 断网补传闭环。

---

## 系统总览架构

```mermaid
flowchart LR
    subgraph Field["现场信号与片上/板载外设"]
        ADC["ADC1 4路 1kHz<br/>电位器/光敏/MCU结温/VREFINT"]
        NVM["I2C1 24C02N<br/>SPI1 RC25Q128 16MB"]
        IO["LED / BEEP / KEY0~2 / WK_UP"]
    end

    subgraph MCU["STM32F407ZGT6 (168 MHz · FreeRTOS)"]
        BL["独立裸机 Bootloader<br/>32 KB · A/B XIP + CoW 双 Meta"]
        ACQ["task_acq (Prio 32)<br/>DMA双缓冲 · IIR滤波 · 两点标定"]
        FSM["task_fsm (Prio 28)<br/>四态容错 · 联合喂 IWDG · 黑匣子"]
        COMM["task_comm (Prio 24)<br/>CAN1 500kbps · Bus-Off 自恢复"]
        MB["共享 modbus_core + Mutex 寄存器表<br/>task_rtu (18) · task_tcp (16)"]
        CLI["task_cli (Prio 16)<br/>USART1 DMA+lwrb · 诊断命令行"]
        ACQ -->|Queue| COMM
        ACQ -.->|EventGroup| FSM
        COMM -.->|EventGroup| FSM
        CLI -.->|EventGroup| FSM
        COMM --> MB
    end

    subgraph Host["上位机与 Linux 边缘侧"]
        CAN_HOST["CANable 2.0 / Cangaroo<br/>0x181 遥测 · 0x201 遥控"]
        RTU_HOST["Modbus Poll / RS485 主站<br/>115200 8N1 · 从站 0x01"]
        GW["Linux C 边缘网关 (systemd)<br/>Modbus TCP → SQLite WAL → MQTT QoS1"]
        BROKER["Mosquitto MQTT Broker<br/>遥测上报 · LWT遗嘱 · 下行遥控"]
        GW <-->|MQTT QoS1| BROKER
    end

    ADC -->|TIM3 TRGO + DMA2| ACQ
    NVM <--> MCU
    IO <--> FSM
    COMM <-->|"CAN1 (TJA1040)"| CAN_HOST
    MB <-->|"USART3 + PG8 DE (SP3485)"| RTU_HOST
    MB <-->|"ETH RMII (LAN8720A · :502)"| GW
```

---

## 核心功能一览

| 模块 | 核心设计要点 |
|---|---|
| **四层解耦固件架构** | `BSP → Drivers → Middleware → App` 严格分层；`Middleware`（`lwrb`、`cli_shell`、`signal_proc`、`fault_fsm`、`modbus_core`、`modbus_reg`、`modbus_rtu_crc`、`boot_meta`）全纯 C 编写，零 HAL/RTOS 耦合，可直接跨平台移植。 |
| **实时采集与信号处理** | `TIM3` 1 kHz 硬件 TRGO 触发 `ADC1`（4 路真实物理信号：`PA5` 电位器、`PA6←PF7` 光敏、`IN16` 片上结温、`IN17` `VREFINT`）+ `DMA2` 乒乓双缓冲（20 ms 帧）；纯 C 一阶 IIR 滤波 + 两点线性标定 + ST 出厂校准寄存器反推 `VDDA` 与 MCU 结温。 |
| **工业多总线零冲突并发** | 通过 `P6↔P10` 飞线释放 `PA2 (ETH_MDIO)`，实现 **`CAN1` + `RS485 (USART3)` + `Ethernet (LAN8720A)` + `I2C1` + `SPI1` + `USART1`** 全物理零冲突同时在线。 |
| **共享核双协议 Modbus** | `Modbus TCP (:502)` 与 `Modbus RTU (RS485, Slave 0x01)` **零修改复用同一份 `modbus_core` 与互斥寄存器表**（18 路输入寄存器 + 8 路保持寄存器），支持 `0x03/0x04/0x06/0x10` 与标准异常码 `0x01/0x02/0x03`；RS485 采用 `TIM4` 1.75 ms (3.5T) 硬件切帧与 **`TC` 发送完成中断**精准切换 `PG8 (DE)`。 |
| **CAN 2.0B 与 Bus-Off 自恢复** | `500 kbps`（采样点 `85.7%`）、32 位硬件掩码过滤器（`0x200~0x20F`，强制标准数据帧）、关闭 `LECIE` 防无应答中断风暴、禁用 `ABOM` 并实现非阻塞三态软件自恢复状态机，联动整机 `fault_fsm`。 |
| **容错、黑匣子与 A/B OTA** | 四态状态机（`INIT/RUN/FAULT/RECOVER`）+ `EventGroup(0x7)` 全任务签到联合喂 2 s `IWDG` + `HardFault` 栈帧捕获（CCMRAM 固定区 + SPI Flash 持久化 + `addr2line` 源码反查）；独立 32 KB Bootloader 支持 A/B 双 384 KB XIP 槽位、双 `BootMeta` 乒乓写时复制（CoW）、CRC32 校验与 3 次失败自动回滚。 |
| **Linux 用户态 C 边缘网关** | 纯 C11 + `pthread` 双线程（`-Wall -Wextra -Wpedantic` 0 警告）+ 非阻塞 Socket Modbus TCP 客户端 + **SQLite3 WAL 预写 Outbox 断网缓存** + Paho MQTT QoS1 / LWT 遗嘱 / 反向遥控，部署为 `systemd` 守护进程。 |

---

## 真机实测核心指标

> 所有数据均在普中麒麟 `STM32F407ZGT6` 真机、众仪 `ZT-109` 万用表、24 MHz 逻辑分析仪及 WSL2 Ubuntu 环境下实测获得。

| 测试维度 | 实测指标 |
|---|---|
| **实时性调度抖动** | 6 任务 + 以太网/RS485/CAN 并发下，20 ms 采集周期实测最大抖动 **`3 ~ 8 µs`**；Modbus TCP `2,302 req/s` 洪峰压测下 **`max_jitter = 13 µs`**、`ADC OVR = 0`、`q_drop = 0` |
| **模拟量采集与标定** | 众仪 `ZT-109` 实测板载 `3.318 V`；`CH0 (PA5)` 标定前误差 `+20.0 mV (0.61% FS)` → 两点标定后压降至 **`+14.0 mV (0.42% FS)`**；片上 `VREFINT` 反推 `VDDA = 3258~3263 mV`，MCU 结温 `45.1~46.0 °C` |
| **CAN 2.0B 与 Bus-Off** | 断电终端阻值实测 **`60.88 Ω`**；4 次物理短接 `CANH/CANL`（含 6.1 s 持续短接）全部触发 `BOFF → FAULT`，松手自动恢复（清零耗时 **`19,991~19,992 µs`**，IWDG 零误复位） |
| **RS485 Modbus RTU** | `115200 8N1` 连续 `200 / 200` 次压测耗时 `1.64 s`（**`121.8 req/s`**，均 RTT `8.18 ms`，`err = 0`）；`Modbus Poll` 双窗 1,518 次轮询零错误；错 CRC 静默丢弃 |
| **LwIP Modbus TCP** | `100M Full-Duplex` 直连 `ping < 1 ms`；连续 **`5000 / 5000`** 次无间隔压测耗时 `2.17 s`（**`2,302.1 req/s`**，均 RTT `0.43 ms`，最大 `1.50 ms`，`err = 0`） |
| **Bootloader A/B OTA** | 裸机体积 `20,160 B / 32 KB`；`A→B` 串口 OTA `91,544 B` 耗时 `9.36 s`（`retries = 0`）；坏固件连续 3 次 `IWDG` 复位自动回滚；升级中途随机拔电 **`10 / 10`** 无损回到原稳定槽位 |
| **HardFault 黑匣子** | 精确捕获 `EXC_RETURN=0xFFFFFFFD (PSP)`、`PC`、`CFSR`、`BFAR`，落盘 SPI Flash 后经 `arm-none-eabi-addr2line` 精准反查至故障源码行 |
| **Linux 边缘网关容灾** | 拔网线插回 `1~2 s` 自动重连；停 Broker 期间遥测落盘 SQLite WAL，恢复后按 `id ASC` 全量补传（**0 丢数**）；`kill -9` 秒发 LWT 离线遗嘱，`systemd` `3 s` 内拉起自愈 |
| **整机 72h 无人值守烤机** | 已通过连续 72h 挂机运行验证（全功能正常、无死机及异常复位） |

---

## 实测总线波形（Saleae Logic 2）

### 1. RS485 Modbus RTU 收发全时序与 `TC` 切向特写
左图：`8B` 请求帧 → `~1.80 ms`（`TIM4` 1.75 ms 3.5T 切帧 + `task_rtu` 组帧）→ `RS485_DE` 高电平 `3.56 ms` 精确包裹 `41B` 应答帧；  
右图：放大至微秒级，铁证末字节 `0xD4` 停止位完全结束后 `~6 µs` 才由 **`TC` 发送完成中断**拉低 `PG8 (DE)`，绝不截断末字节。

| 整帧收发全景（`12 MS/s`） | 发射尾部 `TC` 拉低 `DE` 特写 |
|---|---|
| ![RS485 全景](docs/waveforms/01-rs485-modbus-rtu-full.png) | ![RS485 TC 尾部特写](docs/waveforms/02-rs485-de-tc-turnaround.png) |

### 2. I2C1 (`24C02N`) 写页 ACK 轮询与 SPI1 (`RC25Q128`) 四线读取
左图：`I2C1` `100 kHz` 写入后连续 20+ 次 `NAK → ACK` 写页轮询（无需死等延时）及跨页回读校验；  
右图：`SPI1` `24 MS/s` 采样，`FLASH_CS` `~14.5 µs` 低电平包络，`MOSI: 0x9F` 同步读回 JEDEC ID **`0x52 0x21 0x18`**。

| I2C1 `24C02N` 写入与 ACK 轮询 | SPI1 `RC25Q128` 读 JEDEC ID |
|---|---|
| ![I2C1 写入特写](docs/waveforms/04-i2c1-24c02n-write-detail.jpg) | ![SPI1 JEDEC ID](docs/waveforms/06-spi1-rc25q128-jedec-id.png) |

### 3. CAN1 (`500 kbps`) 周期遥测帧与无 ACK 自动重传
解码标准帧 **`ID = 0x181`**（8B 四路电压载荷 + CRC），且清晰呈现总线无应答时的 **`NAK` → 硬件自动重传**与 `TX/RX` 逐位同步回读：

![CAN1 500kbps 帧解码](docs/waveforms/07-can1-500kbps-0x181-retransmit.jpg)

---

## 仓库目录结构

```text
f407-rtu/
├── bootloader/                  # 独立裸机 Bootloader（FLASH 锁死 32 KB @ 0x08000000）
│   ├── Core/ Drivers/ cmake/    # STM32CubeMX 生成代码（168 MHz, IWDG 3s, USART1 轮询）
│   └── User/                    # boot_flash, boot_meta, boot_meta_store, boot_core
├── app/                         # RTU 主应用工程（STM32CubeMX + CMakePresets 6 套槽位预设）
│   ├── Core/ Drivers/ LWIP/     # CubeMX 生成代码（FreeRTOS CMSIS_V2 + LwIP 2.1.2）
│   └── User/
│       ├── BSP/       (Inc/Src) # bsp_io, bsp_uart, bsp_i2c, bsp_spi, bsp_adc, bsp_timer,
│       │                        # bsp_wdg, bsp_crash, bsp_internal_flash, bsp_can, bsp_rs485
│       ├── Drivers/   (Inc/Src) # drv_i2c_eeprom (24C02N), drv_spi_flash (RC25Q128)
│       ├── Middleware/(Inc/Src) # 纯 C 无 HAL：lwrb, cli_shell, signal_proc, fault_fsm,
│       │                        # boot_meta, boot_meta_store, modbus_reg, modbus_core, modbus_rtu_crc
│       └── App/       (Inc/Src) # app_rtos, app_adc, app_cli, app_modbus_tcp, app_modbus_rtu
├── gateway/                     # Linux 用户态 C11 边缘网关（GCC + CMake + systemd）
│   ├── deploy/                  # f407-gateway.service（单实例） / f407-gateway@.service（多实例模板）
│   └── src/                     # main, mb_tcp_client, store_sqlite, mqtt_bridge, gw_core
├── tools/                       # PC 端自动化验证脚本（串口 OTA / Modbus TCP & RTU 压测）
│   ├── ota_send.py
│   ├── modbus_tcp_test.py
│   └── modbus_rtu_test.py
└── docs/                        # 核心架构、通信协议、可靠性/OTA 设计与实拍波形
    ├── 01-architecture.md
    ├── 02-protocols.md
    ├── 03-reliability-and-ota.md
    └── waveforms/
```

---

## 快速构建与验证

### 1. 构建 Bootloader 与 App（Windows / Linux + `arm-none-eabi-gcc` + `CMake` + `Ninja`）
```bash
# 1) 编译 32 KB 独立 Bootloader (烧录至 0x08000000)
cmake --preset Debug -S bootloader
cmake --build --preset Debug

# 2) 编译 App Slot A (烧录至 0x08020000) 或 Slot B (用于 OTA 升级至 0x08080000)
cmake --preset Debug-SlotA -S app
cmake --build --preset Debug-SlotA

cmake --preset Release-SlotB -S app
cmake --build --preset Release-SlotB
```

### 2. 编译、部署与使用 Linux C 边缘网关（Ubuntu / WSL2）

#### (1) 安装依赖与编译
```bash
sudo apt install -y build-essential cmake libsqlite3-dev libpaho-mqtt-dev mosquitto mosquitto-clients

cd gateway
cmake --preset Release -S .
cmake --build --preset Release
```

#### (2) 命令行直接运行（支持单机多实例）
每个实例通过 `--device-id <id>`（默认 `0`）自动隔离 `client_id`（`f407-rtu-gateway-<id>`）、4 路 MQTT Topic（`rtu/f407/<id>/...`）及默认数据库路径（`/tmp/f407_gateway_<id>.db`）：
```bash
# 运行 0 号实例（默认连 192.168.10.2:502）
./build/Release/f407_gateway --device-id 0 --rtu-host 192.168.10.2 --rtu-port 502 --broker tcp://127.0.0.1:1883 --interval-ms 1000

# 并行托管第 2 台 RTU（1 号实例，自动使用独立 client_id / Topic / SQLite 文件）
./build/Release/f407_gateway --device-id 1 --rtu-host 192.168.10.3 --rtu-port 502 --broker tcp://127.0.0.1:1883
```

#### (3) 安装为 `systemd` 后台守护服务
```bash
# 安装二进制到系统路径
sudo install -m 755 build/Release/f407_gateway /usr/local/bin/f407_gateway

# 方式 A：单实例守护（默认托管 0 号机）
sudo cp deploy/f407-gateway.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now f407-gateway.service
sudo journalctl -u f407-gateway.service -f

# 方式 B：多实例模板守护（按编号 @0 / @1 独立启停与故障隔离）
sudo cp deploy/f407-gateway@.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo mkdir -p /etc/f407-gateway
echo -e "RTU_HOST=192.168.10.2\nRTU_PORT=502" | sudo tee /etc/f407-gateway/rtu-0.env
echo -e "RTU_HOST=192.168.10.3\nRTU_PORT=502" | sudo tee /etc/f407-gateway/rtu-1.env
sudo systemctl enable --now f407-gateway@0 f407-gateway@1
sudo journalctl -u f407-gateway@0 -f
```

#### (4) MQTT 实时监控与下行遥控快速体验
```bash
# 实时订阅 0 号机全部消息（遥测 / 在线状态 / 指令回执）
mosquitto_sub -t 'rtu/f407/0/#' -v

# 下发遥控指令示例（完整指令表与格式见 docs/02-protocols.md）
mosquitto_pub -t 'rtu/f407/0/cmd' -m '{"cmd":"inject_transient"}'   # 注入瞬态故障（3s 自动恢复）
mosquitto_pub -t 'rtu/f407/0/cmd' -m '{"cmd":"inject_permanent"}'   # 注入永久故障（锁死 FAULT + 断继电器）
mosquitto_pub -t 'rtu/f407/0/cmd' -m '{"cmd":"clear_fault"}'        # 远程人工清障恢复 RUN
mosquitto_pub -t 'rtu/f407/0/cmd' -m '{"alpha_x1000": 250}'         # 动态调整低通滤波系数 (1~1000)
mosquitto_pub -t 'rtu/f407/0/cmd' -m '{"alarm_thresh_mv": 2800}'    # 动态调整电压告警阈值 (0~3300 mV)
```

### 3. 自动化回归测试脚本
```bash
python tools/modbus_tcp_test.py 192.168.10.2    # Modbus TCP 功能 + 5000 次压测
python tools/modbus_rtu_test.py COM9            # RS485 Modbus RTU 功能 + 异常码 + 200 次压测
python tools/ota_send.py COM3 app/build/Debug-SlotB/f407-rtu-app.bin  # 串口分包 A/B OTA
```

---

## 核心文档导航

* **[01-architecture.md](docs/01-architecture.md)** — 硬件零冲突引脚分配、四层软件架构、FreeRTOS 6 任务优先级梯队与 Linux 网关双线程模型
* **[02-protocols.md](docs/02-protocols.md)** — 共享 Modbus 寄存器映射表、CAN 2.0B 报文矩阵与硬件过滤配置、MQTT Topic 契约
* **[03-reliability-and-ota.md](docs/03-reliability-and-ota.md)** — 1 MB Flash 分区与双 `BootMeta` 乒乓回滚机制、四态容错状态机、联合喂狗与 `HardFault` 黑匣子
