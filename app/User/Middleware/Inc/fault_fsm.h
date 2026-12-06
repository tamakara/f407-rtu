#ifndef FAULT_FSM_H
#define FAULT_FSM_H

#include <stdbool.h>
#include <stdint.h>

/* 工业设备四态容错状态机 */
typedef enum
{
  FAULT_FSM_INIT = 0,
  FAULT_FSM_RUN,
  FAULT_FSM_FAULT,
  FAULT_FSM_RECOVER
} fault_fsm_state_t;

/* 分级故障位图（支持多故障同时挂起与按位清除） */
#define FAULT_BIT_NONE 0UL
#define FAULT_BIT_SELF_TEST (1UL << 0U)  /* 上电自检失败 */
#define FAULT_BIT_ADC_OVR (1UL << 1U)    /* ADC DMA 溢出 */
#define FAULT_BIT_TASK_MISS (1UL << 2U)  /* 任务签到缺勤 */
#define FAULT_BIT_TRANSIENT (1UL << 3U)  /* 瞬态抖动故障（退避一次即自愈） */
#define FAULT_BIT_PERMANENT (1UL << 4U)  /* 持久/断线故障（重试超限后锁死） */
#define FAULT_BIT_CAN_BUSOFF (1UL << 5U) /* CAN1 总线 Bus-Off 离线 */

typedef struct
{
  uint32_t backoff_ms; /* FAULT → RECOVER 退避冷静时间（如 1500 ms） */
  uint32_t recover_ms; /* RECOVER 自检观察窗口时间（如 1000 ms） */
  uint8_t max_retries; /* 允许自动重试次数上限（如 3 次） */
} fault_fsm_cfg_t;

typedef struct
{
  fault_fsm_cfg_t cfg;
  fault_fsm_state_t state;
  uint32_t active_mask;      /* 当前仍然存在的故障源位图 */
  uint32_t auto_clear_mask;  /* 进入 RECOVER 时可自动自愈的瞬态故障位图 */
  uint32_t state_elapsed_ms; /* 当前状态已停留时间 */
  uint8_t retry_count;       /* 本轮故障已尝试自愈次数 */
  bool latched;              /* true 表示重试超限已锁死，必须人工清除 */
  bool safe_output;          /* true 表示当前处于安全输出保护态 */
  uint32_t total_faults;     /* 历史累计进入 FAULT 次数 */
  uint32_t total_recovers;   /* 历史累计自动自愈成功次数 */
} fault_fsm_t;

void fault_fsm_init(fault_fsm_t *fsm, const fault_fsm_cfg_t *cfg);
void fault_fsm_finish_init(fault_fsm_t *fsm, bool self_test_ok);

/* 上报故障：auto_recoverable=true 表示尝试自愈时可自动清除该瞬态源 */
void fault_fsm_report(fault_fsm_t *fsm, uint32_t fault_bits, bool auto_recoverable);

/* 外部真实传感器恢复正常时清除对应故障源 */
void fault_fsm_clear_source(fault_fsm_t *fsm, uint32_t fault_bits);

/* 人工排查后（KEY0 / CLI）强制解锁并回到 RUN */
void fault_fsm_manual_clear(fault_fsm_t *fsm);

/* 固定周期推进状态机（如每 100 ms 调用一次），返回是否发生状态迁移 */
bool fault_fsm_tick(fault_fsm_t *fsm, uint32_t elapsed_ms);

const char *fault_fsm_state_str(fault_fsm_state_t state);

#endif /* FAULT_FSM_H */
