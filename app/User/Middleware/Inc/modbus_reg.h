#ifndef MODBUS_REG_H
#define MODBUS_REG_H

#include <stdbool.h>
#include <stdint.h>

/* ==================== 共享 Modbus 寄存器表地址定义 (0-based) ==================== */

/* 输入寄存器 (功能码 0x04 只读, 工业地址 30001~30018) */
#define MB_IR_CH0_MV          0U  /* PA5 (板载电位器 AD1) 标定电压 (mV, int16) */
#define MB_IR_CH1_MV          1U  /* PA6 标定电压 (mV) */
#define MB_IR_CH2_MV          2U  /* PB0 标定电压 (mV) */
#define MB_IR_CH3_MV          3U  /* PB1 标定电压 (mV) */
#define MB_IR_CH0_RAW         4U  /* CH0 原始 ADC 码值 (0..4095) */
#define MB_IR_CH1_RAW         5U
#define MB_IR_CH2_RAW         6U
#define MB_IR_CH3_RAW         7U
#define MB_IR_CH0_FLT         8U  /* CH0 IIR 滤波后 ADC 码值 (0..4095) */
#define MB_IR_CH1_FLT         9U
#define MB_IR_CH2_FLT        10U
#define MB_IR_CH3_FLT        11U
#define MB_IR_FSM_STATE      12U  /* 0=INIT, 1=RUN, 2=FAULT, 3=RECOVER */
#define MB_IR_FAULT_MASK     13U  /* 故障位图低 16 位 */
#define MB_IR_SYS_FLAGS      14U  /* bit0=latched, bit1=safe_out, bit8=slot(0=A,1=B) */
#define MB_IR_UPTIME_SEC     15U  /* 系统运行秒数 (低 16 位) */
#define MB_IR_ACQ_SEQ        16U  /* 采集快照序号 (每 20ms +1) */
#define MB_IR_MAX_JITTER_US  17U  /* 20ms 采集最大抖动 (us) */
#define MB_INPUT_REG_COUNT   18U

/* 保持寄存器 (功能码 0x03 读 / 0x06 单写 / 0x10 多写, 工业地址 40001~40008) */
#define MB_HR_IIR_ALPHA_X1000  0U /* 一阶 IIR 滤波系数 * 1000 (1..1000, 默认 80) */
#define MB_HR_CTRL_CMD         1U /* 遥控命令: 1=注瞬态故障, 2=注永久故障, 3=清故障 (自动归零) */
#define MB_HR_ALARM_THRESH_MV  2U /* 电压越限告警阈值 (mV, 0..3300, 默认 3000) */
#define MB_HR_SCRATCH_0        3U /* 通用读写测试寄存器 0 */
#define MB_HR_SCRATCH_1        4U /* 通用读写测试寄存器 1 */
#define MB_HR_SCRATCH_2        5U /* 通用读写测试寄存器 2 */
#define MB_HR_SCRATCH_3        6U /* 通用读写测试寄存器 3 */
#define MB_HR_SCRATCH_4        7U /* 通用读写测试寄存器 4 */
#define MB_HOLDING_REG_COUNT   8U

/* 遥控命令码 (写入 MB_HR_CTRL_CMD) */
#define MB_CTRL_CMD_NONE             0U
#define MB_CTRL_CMD_INJECT_TRANSIENT 1U
#define MB_CTRL_CMD_INJECT_PERMANENT 2U
#define MB_CTRL_CMD_CLEAR_FAULT      3U

typedef void (*modbus_lock_fn_t)(void);

/*
 * 保持寄存器写回调:
 * 返回 true  -> 允许写入 (若 *store_val 被改为 0 如自清零命令, 按修改值落表)
 * 返回 false -> 数值非法, 协议栈自动回标准异常码 0x03 (ILLEGAL DATA VALUE)
 */
typedef bool (*modbus_write_cb_t)(uint16_t addr, uint16_t *io_val);

void modbus_reg_init(void);
void modbus_reg_set_lock_hooks(modbus_lock_fn_t lock_fn, modbus_lock_fn_t unlock_fn);
void modbus_reg_set_write_cb(modbus_write_cb_t cb);

/* 由采集/通信任务批量刷新整张输入寄存器快照 (单次加锁, 保证多通道时间戳一致、无数据撕裂) */
void modbus_reg_update_inputs(const uint16_t values[MB_INPUT_REG_COUNT]);

/* 同步内部参数到保持寄存器 (如 CLI 改了 alpha 后同步刷新 HR[0]) */
void modbus_reg_sync_holding(uint16_t addr, uint16_t val);

/* 供纯 C Modbus 协议核 (TCP 与未来 RTU 共同调用) 并发安全读写 */
bool modbus_reg_read_inputs(uint16_t start_addr, uint16_t qty, uint16_t *out_buf);
bool modbus_reg_read_holdings(uint16_t start_addr, uint16_t qty, uint16_t *out_buf);
bool modbus_reg_write_holding(uint16_t addr, uint16_t val);
bool modbus_reg_write_holdings(uint16_t start_addr, uint16_t qty, const uint16_t *values);

#endif /* MODBUS_REG_H */
