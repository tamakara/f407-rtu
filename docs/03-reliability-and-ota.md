# 可靠性机制与 Bootloader A/B 分区设计

本文档描述 `f407-rtu` 在固件升级断电安全、异常故障自愈、软件死锁兜底及崩溃现场追溯四个维度的底层机制。

---

## 1. 1 MB Flash 非均匀分区与 CCMRAM 共享区

STM32F407ZGT6 内部 1 MB Flash 扇区大小非均匀（`4×16 KB + 64 KB + 7×128 KB`），工程按擦除粒度精准对齐规划，**双业务槽位完全对称（各 384 KB）**且采用 XIP 就地执行：

| 扇区 | 起始地址 | 大小 | 用途与保护约束 |
|---|---|---|---|
| `Sector 0 ~ 1` | `0x08000000` | `32 KB` | **独立裸机 Bootloader**（实测 Debug `20,160 B`，驱动层硬编码防自擦守卫） |
| `Sector 2` | `0x08008000` | `16 KB` | **`BootMeta_A`**（双份乒乓元数据副本 A） |
| `Sector 3` | `0x0800C000` | `16 KB` | **`BootMeta_B`**（双份乒乓元数据副本 B） |
| `Sector 4` | `0x08010000` | `64 KB` | 保留 / 参数区 |
| `Sector 5 ~ 7` | `0x08020000` | `384 KB` | **`App Slot A`**（`VECT_TAB_OFFSET = 0x20000`） |
| `Sector 8 ~ 10` | `0x08080000` | `384 KB` | **`App Slot B`**（`VECT_TAB_OFFSET = 0x80000`） |
| `Sector 11` | `0x080E0000` | `128 KB` | 保留区 |

* **CCMRAM 末 256 B 固定跨版本共享区**（链接脚本留空，软复位不丢失）：
  * `0x1000FF00 ~ 0x1000FFEF` (`240 B`)：`HardFault` 崩溃遗言固定区（带魔数与 CRC32）
  * `0x1000FFF4 ~ 0x1000FFF8` (`8 B`)：Bootloader 透传给 App 的原始 `RCC->CSR` 复位原因信箱
  * `0x1000FFFC` (`4 B`)：App 请求软复位进入 Bootloader 救援壳信箱（魔数 `0xB007CAFE`）

---

## 2. 双 `BootMeta` 乒乓写时复制（CoW）与自动回滚

`boot_meta_t` 严格锁定为 **64 字节**（`_Static_assert(sizeof(boot_meta_t) == 64)`），包含 `magic("BOOT")`、递增提交号 `seq`、`active_slot`、`state (CONFIRMED / PENDING_VERIFY)`、`trials_left`、双槽位长度与 IEEE CRC-32 以及前 60 字节的 `meta_crc32`。

* **掉电原子性原理**：每次更新元数据时，**永不擦除当前最新副本**，而是擦写另一份较旧的 `BootMeta` 扇区并令 `seq + 1`。即使在擦写中途任意毫秒突然断电，上电时另一份完整副本依然校验通过，实现 100% 掉电无损（真机拔电实测 **10 / 10 通过**）。
* **OTA 与 3 次失败自动回滚流程**：

```mermaid
stateDiagram-v2
    [*] --> ReadMeta: 上电读取 BootMeta_A/B\n取 CRC 有效且 seq 最大者
    ReadMeta --> RescueShell: 均无效 / 按 KEY0·WK_UP / 救援信箱命中
    RescueShell --> WriteInactive: 串口分包写入空闲槽 + 整包 CRC32 校验
    WriteInactive --> SetPending: CoW 写新 Meta\nstate=PENDING_VERIFY, trials=3, active=新槽
    SetPending --> ReadMeta: 软复位

    ReadMeta --> BootActive: state == CONFIRMED\n校验向量表与 CRC32
    ReadMeta --> DecTrial: state == PENDING_VERIFY\n且 trials_left > 0
    DecTrial --> BootActive: CoW 写回 trials_left - 1\n5步安全跳转新槽

    BootActive --> Confirmed: App 开机 2.0s 全任务健康\nCoW 盖章 state = CONFIRMED
    BootActive --> ReadMeta: 坏固件死机 / 2s IWDG 复位

    ReadMeta --> Rollback: state == PENDING_VERIFY\n且 trials_left == 0
    Rollback --> BootActive: active 切回旧槽 · rollback_count++\nstate = CONFIRMED 自动救活
```

* **5 步安全跳转时序**（杜绝 Bootloader 残留中断在 App 启动瞬间触发 HardFault）：
  1. `__disable_irq()` 关总中断；
  2. 停 `SysTick` 并清零全部 NVIC `ICER[0..7]` / `ICPR[0..7]`；
  3. 通过 CCMRAM 信箱透传 `RCC->CSR` 并调用 `HAL_RCC_DeInit()` 复位时钟树；
  4. 配置 `SCB->VTOR = slot_addr` 与 `__set_MSP(*(uint32_t *)slot_addr)`；
  5. 跳转至 `*(uint32_t *)(slot_addr + 4)` 执行 App `Reset_Handler`。

---

## 3. 四态容错状态机、联合看门狗与 `HardFault` 黑匣子

### 3.1 四态容错状态机 (`fault_fsm`)
* **四态流转**：`INIT`（上电自检） → `RUN`（绿灯 1 Hz 心跳） → `FAULT`（红灯告警 + 进入安全输出态） → `RECOVER`（退避冷静 `1500 ms` 后进入 `1000 ms` 观察窗）。
* **分级处理**：
  * **瞬态故障**（如 `KEY1` / `FAULT_BIT_TRANSIENT` / `CAN Bus-Off`）：退避一次且故障源消失后自动自愈回到 `RUN`；
  * **持久故障**（如 `KEY2` / `FAULT_BIT_PERMANENT`）：连续 3 次自愈失败后置位 **`latched = true`** 锁死在安全态（红灯常亮 + 蜂鸣器告警），须由人工通过 `KEY0`、CLI、Modbus `HR[1]=3` 或 CAN `0x201(0x02)` 清除解锁。

### 3.2 联合喂狗与死锁防漏检
* `IWDG` 硬件看门狗超时设为 **`2.0 s`**（调试冻结防单步误复位）。
* 绝不由空闲任务或单一定时器盲目喂狗，而是由 `task_fsm`（优先级 28）通过 `xEventGroupWaitBits(EVT_BIT_ACQ | EVT_BIT_COMM | EVT_BIT_CLI)` 要求采集、通信、CLI **全员按时签到（`0x7`）**才执行喂狗；任一核心任务死锁或饿死，2 秒内必由硬件 `IWDG` 复位并通过 `RCC->CSR` 精准上报 `IWDG_WATCHDOG`。

### 3.3 `HardFault` 黑匣子与源码反查
* 汇编入口判断 `EXC_RETURN` bit2（`0xFFFFFFFD` → `PSP`，`0xFFFFFFF9` → `MSP`），提取硬件自动压栈的 `R0~R3, R12, LR, PC, xPSR` 及 `CFSR / HFSR / DFSR / MMFAR / BFAR`。
* 现场结构体附带 CRC32 写入 CCMRAM 固定区 `0x1000FF00` 并立即软件复位；下次开机由正常任务转存至外部 SPI Flash `0x00FE0000` 扇区持久归档（实测成功定位非法地址写触发的 `PRECISERR / BFARVALID`，经 `arm-none-eabi-addr2line` 精确还原至函数与源码行号）。
