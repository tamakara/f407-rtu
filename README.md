# f407-rtu

基于 `STM32F407ZGT6`（Cortex-M4F，168 MHz）与 Linux 用户态 C 边缘网关构建的工业级远程测控终端（RTU），覆盖多通道模拟量采集滤波、工业双总线通信（CAN 2.0B / Modbus RTU & TCP）、高可靠容错维护（四态状态机 / 联合看门狗 / HardFault 黑匣子 / Bootloader A/B 断电回滚）及端边 MQTT 网络闭环。

## 仓库目录结构

```text
f407-rtu/
├── app/                     # STM32F407 主应用固件（STM32CubeMX + CMake + ARM GCC）
│   ├── Core/ Drivers/ ...   # CubeMX 生成的底层启动与 HAL 驱动代码
│   ├── .vscode/             # VS Code 调试与构建配置（ST-Link GDB Server / pyOCD）
│   └── User/                # 全部用户手写源码（严格四层解耦）
│       ├── BSP/       (Inc/Src) # 板级硬件封装（唯一直接调用 HAL/寄存器的层）
│       ├── Drivers/   (Inc/Src) # 片外芯片驱动（SPI Flash / EEPROM / 传感器，仅调 BSP）
│       ├── Middleware/(Inc/Src) # 纯标准 C 中间件（严禁 #include HAL，可跨平台复用）
│       └── App/       (Inc/Src) # 应用入口与 FreeRTOS 任务编排
├── bootloader/              # 独立 A/B 分区 Bootloader 引导工程
├── gateway/                 # Linux 用户态 C 边缘网关（Socket / pthread / SQLite3 / MQTT）
├── docs/                    # 寄存器映射表、CAN 协议表、Flash 分区表与架构文档
└── test_logs/               # 滤波标定、故障注入、断电回滚与 72h 长稳实测日志
```

## 硬件平台基准（普中麒麟 `STM32F407ZGT6`）

* **时钟**：HSE = `8 MHz` → `PLLM=8, PLLN=336, PLLP=2` → `SYSCLK=168 MHz`（`APB1=42 MHz`, `APB2=84 MHz`）
* **调试与日志**：SWD（`PA13/PA14`，释放 `PB3/PB4`）；`USART1`（`PA9/PA10` 经板载 `CH340C`）
* **外设规划**：
  * `I2C1`（`PB8/PB9`）：`24C02`、`MPU6050`
  * `SPI1`（`PB3/PB4/PB5`, `CS=PB14`）：板载 SPI Flash
  * `ADC1`（`PA5/PA6/PB0/PB1`）：4 路模拟量采集 + DMA 双缓冲
  * `CAN1`（`PA11/PA12`）：板载 `TJA1040`（5V 供电）
  * `USART3`（`PB10/PB11`, `DE=PG8`）：飞线接板载 `SP3485`（规避 `PA2` 与以太网冲突）
  * `ETH RMII`（`LAN8720A` + `PD3` 复位）：Modbus TCP
