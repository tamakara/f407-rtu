# 通信协议与寄存器映射规格

本系统实现三条工业/物联网通信链路：**Modbus TCP (`:502`)**、**RS485 Modbus RTU (Slave `0x01`)**、**CAN 2.0B (`500 kbps`)** 及 **边缘网关 MQTT**。其中 Modbus TCP 与 RS485 RTU **零修改复用同一份 `modbus_core` 协议核与互斥寄存器表**。

---

## 1. 共享 Modbus 寄存器映射表

* **支持功能码**：`0x03`（读保持寄存器）、`0x04`（读输入寄存器）、`0x06`（写单个保持寄存器）、`0x10`（写多个保持寄存器）
* **支持异常码**：`0x01`（非法功能码）、`0x02`（非法数据地址/数量）、`0x03`（非法数据值）
* **并发一致性**：`task_comm` 每 20 ms 单次加锁整表原子刷新输入寄存器（防多通道数据撕裂）；写保持寄存器的业务回调在释放 `s_mb_mutex` 后执行，杜绝与 `s_fsm_mutex` 交叉死锁。

### 1.1 输入寄存器（功能码 `0x04` 只读，工业地址 `30001 ~ 30018`）

| 0-based 地址 | 工业地址 | 宏定义 | 类型 / 单位 | 说明 |
|---|---|---|---|---|
| `0` | `30001` | `MB_IR_CH0_MV` | `int16` (mV) | `CH0 (PA5)` 板载电位器标定后电压 |
| `1` | `30002` | `MB_IR_CH1_MV` | `int16` (mV) | `CH1 (PA6←PF7)` 板载光敏电阻电压 |
| `2` | `30003` | `MB_IR_CH2_MV` | `int16` (mV) | `CH2 (ADC1_IN16)` 片上温度传感器电压 |
| `3` | `30004` | `MB_IR_CH3_MV` | `int16` (mV) | `CH3 (ADC1_IN17)` 内部基准 `VREFINT` 电压 |
| `4 ~ 7` | `30005 ~ 30008` | `MB_IR_CH0_RAW ~ CH3_RAW` | `uint16` | 4 通道原始 12-bit ADC 均值 (`0..4095`) |
| `8 ~ 11` | `30009 ~ 30012` | `MB_IR_CH0_FLT ~ CH3_FLT` | `uint16` | 4 通道一阶 IIR 滤波后 ADC 值 (`0..4095`) |
| `12` | `30013` | `MB_IR_FSM_STATE` | `uint16` | 容错状态机：`0=INIT`, `1=RUN`, `2=FAULT`, `3=RECOVER` |
| `13` | `30014` | `MB_IR_FAULT_MASK` | `uint16` | 故障位图：`bit0=自检`, `bit1=ADC_OVR`, `bit2=TASK_MISS`, `bit3=瞬态`, `bit4=持久`, `bit5=CAN_BUSOFF` |
| `14` | `30015` | `MB_IR_SYS_FLAGS` | `uint16` | `bit0=latched`（锁死）, `bit1=safe_out`（安全输出）, `bit8=slot`（`0=SlotA`, `1=SlotB`） |
| `15` | `30016` | `MB_IR_UPTIME_SEC` | `uint16` (s) | 系统运行秒数（低 16 位） |
| `16` | `30017` | `MB_IR_ACQ_SEQ` | `uint16` | 20 ms 采集快照递增序号 |
| `17` | `30018` | `MB_IR_MAX_JITTER_US` | `uint16` (µs) | 20 ms 采集最大调度抖动峰值 |

### 1.2 保持寄存器（功能码 `0x03 / 0x06 / 0x10`，工业地址 `40001 ~ 40008`）

| 0-based 地址 | 工业地址 | 宏定义 | 默认值 | 取值与功能说明 |
|---|---|---|---|---|
| `0` | `40001` | `MB_HR_IIR_ALPHA_X1000` | `80` | 一阶 IIR 滤波系数 $\alpha \times 1000$，合法范围 `1 ~ 1000`（超范围回异常码 `0x03`） |
| `1` | `40002` | `MB_HR_CTRL_CMD` | `0` | 遥控命令（执行后自动归零）：`1`=注入瞬态故障，`2`=注入持久故障，`3`=人工清故障解锁 |
| `2` | `40003` | `MB_HR_ALARM_THRESH_MV` | `3000` | 电压越限告警阈值（`0 ~ 3300 mV`） |
| `3 ~ 7` | `40004 ~ 40008` | `MB_HR_SCRATCH_0 ~ 4` | `0` | 通用可读写测试寄存器（用于 `0x10` 多寄存器写校验） |

### 1.3 RS485 RTU 物理与链路层参数
* **串口参数**：`115200 bps`, `8-N-1`，从站地址 **`0x01`**，CRC-16/Modbus（多项式 `0xA001`，低字节在前）。
* **3.5T 切帧**：`TIM4` 硬件定时器精确设定 **`1750 µs` (`1.75 ms`)**，`RXNE` 每收到 1 字节重装计数，静默超时触发帧就绪并切换双缓冲防撕裂。
* **半双工切向**：`TXE` 装填最后一字节后关闭 `TXEIE` 并打开 `TCIE`，待硬件移位寄存器连同停止位全部发出后在 **`TC` 中断**内拉低 `PG8 (DE)`（实测波形见 [README](../README.md)）。

---

## 2. CAN 2.0B 报文矩阵与硬件过滤

* **物理层与位定时**：`CAN1 (PA11/PA12)` 经板载 `TJA1040`，`APB1 = 42 MHz`，`PSC = 6, BS1 = 11 TQ, BS2 = 2 TQ, SJW = 1 TQ` → **`500 kbps`**，采样点 **`(1 + 11) / 14 = 85.7%`**（断电实测双端终端电阻 **`60.88 Ω`**）。
* **32 位硬件掩码过滤器（Filter Bank 0 → FIFO0）**：
  * 仅放行标准数据帧 **`0x200 ~ 0x20F`**（`Mask = 0x7F0`，且强制校验 `IDE = 0`、`RTR = 0`），无关 ID（如 `0x300`）由硬件静默丢弃，零 CPU 中断开销。
* **Bus-Off 防风暴与软件自恢复**：关闭 `LECIE` 防止无应答时触发 4,000 次/s 中断风暴；禁用硬件 `ABOM`，`BOFF` 后置位 `FAULT_BIT_CAN_BUSOFF`，由非阻塞三态机周期探测总线释放并执行软件重初始化恢复（实测清零恢复耗时 `19,991~19,992 µs`）。

| CAN ID (11-bit) | 方向 | 周期 / 触发 | DLC | 字节布局（Little-Endian） |
|---|---|---|---|---|
| **`0x181`** | TX（上行） | 20 ms 周期 | 8 | `B0..B1`: `CH0_mV`，`B2..B3`: `CH1_mV`，`B4..B5`: `CH2_mV`，`B6..B7`: `CH3_mV` |
| **`0x182`** | TX（上行） | 200 ms 心跳 / 状态变更立即发 | 8 | `B0`: `fsm_state`，`B1`: `fault_mask`，`B2`: `flags(bit0=slot, bit4=latched, bit5=safe_out)`，`B3`: `TEC`，`B4`: `REC`，`B5`: `ESR(EWGF/EPVF/BOFF)`，`B6..B7`: `acq_seq` |
| **`0x201`** | RX（下行） | 上位机事件触发 | 1~8 | `B0=0x01`: 注入瞬态故障；`B0=0x02`: 清除故障；`B0=0x03`: 注入持久故障；`B0=0xAA`: 原样回环至 `0x202` |
| **`0x202`** | TX（上行） | 收到 `0x201(0xAA)` 立即回复 | 同请求 | 原样回环请求帧全部载荷（用于总线往返丢包与错码校验） |

---

## 3. Linux 边缘网关 MQTT 协议契约

* **多实例隔离**：通过 `--device-id <id>`（默认 `0`）动态生成独立 `client_id`（`f407-rtu-gateway-<id>`）、本地数据库文件（`/tmp/f407_gateway_<id>.db`）与 4 路 Topic，支持单机多实例并行托管多台 RTU。
* **QoS 与遗嘱**：所有消息采用 **QoS 1**（阻塞确认 `PUBACK` 后才删除本地 SQLite WAL 记录）；连接 Broker 时注册 **LWT 离线遗嘱**（`retain = true`）。

| Topic（`<id>` 默认为 `0`） | 方向 | 说明与载荷示例 |
|---|---|---|
| **`rtu/f407/<id>/telemetry`** | 网关 → Broker | 每 1 s 上报采集与状态快照 JSON（断网自动入 SQLite WAL，恢复后按 `id ASC` 补传） |
| **`rtu/f407/<id>/status`** | 网关 → Broker | 保留消息（`retain=true`）：上线 `{"status":"online"}`；正常退出 `{"status":"offline","reason":"graceful_stop"}`；强杀/断电由 Broker 自动广播 LWT `{"status":"offline","reason":"lwt"}` |
| **`rtu/f407/<id>/cmd`** | 云端 → 网关 | 下行遥控命令（由 Paho 回调入内存队列，采集线程独占 Modbus Socket 写 STM32 `HR[0..2]`，延迟 ≤ 100 ms） |
| **`rtu/f407/<id>/cmd_ack`** | 网关 → Broker | 下行遥控执行回执 JSON：`{"ok":true,"action":"alpha_x1000=250","reg":0,"val":250}` |

### 3.1 上行遥测载荷示例 (`rtu/f407/<id>/telemetry`)

```json
{"ts_ms":1765000000123,"ch_mv":[1824,912,0,0],"raw":[2272,1135,0,0],"fsm":"RUN","fault_mask":0,"slot":"B","uptime_s":360,"acq_seq":36000,"max_jitter_us":18}
```

### 3.2 下行控制指令全量清单 (`rtu/f407/<id>/cmd`)

网关侧执行严格白名单与数值范围校验，非法或越界 JSON 直接拦截丢弃，不透传给 STM32：

| 下行 JSON 载荷 | 映射寄存器（功能码 `0x06`） | 合法范围 | STM32 执行动作 |
|---|---|---|---|
| `{"cmd":"inject_transient"}` | `HR[1]` = `1` | 固定关键字 | 注入瞬态故障：进入 `FAULT`，3 s 后经 `RECOVER` 自动恢复 `RUN` |
| `{"cmd":"inject_permanent"}` | `HR[1]` = `2` | 固定关键字 | 注入永久故障：锁死 `FAULT` 并拉低继电器输出 |
| `{"cmd":"clear_fault"}` | `HR[1]` = `3` | 固定关键字 | 远程人工清障：退出永久故障并恢复 `RUN` |
| `{"alpha_x1000": 250}` | `HR[0]` = `<val>` | `1 ~ 1000` | 动态修改 ADC 一阶低通滤波系数（$\alpha = \text{val}/1000$） |
| `{"alarm_thresh_mv": 2800}` | `HR[2]` = `<val>` | `0 ~ 3300` | 动态修改电压告警阈值（单位 `mV`） |

#### 命令行联调示例（`mosquitto-clients`）
```bash
# 1) 监听 0 号机遥测、上下线状态与指令回执
mosquitto_sub -t 'rtu/f407/0/#' -v

# 2) 下发遥控命令并观察 cmd_ack 回执
mosquitto_pub -t 'rtu/f407/0/cmd' -m '{"alpha_x1000": 250}'
mosquitto_pub -t 'rtu/f407/0/cmd' -m '{"cmd":"inject_permanent"}'
mosquitto_pub -t 'rtu/f407/0/cmd' -m '{"cmd":"clear_fault"}'
```
