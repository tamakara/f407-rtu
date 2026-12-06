#ifndef APP_RTOS_H
#define APP_RTOS_H

#include "app_adc.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  uint32_t seq;
  uint32_t timestamp_ms;
  app_adc_ch_data_t ch[BSP_ADC_CH_COUNT];
} app_rtos_snapshot_t;

void app_rtos_init(void);
bool app_rtos_get_latest_snapshot(app_rtos_snapshot_t *out);
void app_rtos_print_ps(void);
void app_rtos_on_stack_overflow(const char *task_name);
void app_rtos_on_malloc_failed(void);

/* Step 7: 故障状态机、联合看门狗与崩溃黑匣子接口 */
const char *app_rtos_get_fsm_state_str(void);
void app_rtos_fault_print_status(void);
void app_rtos_fault_inject_transient(void);
void app_rtos_fault_inject_permanent(void);
void app_rtos_fault_clear(void);
bool app_rtos_fault_inject_deadlock(const char *target);
void app_rtos_crash_dump(void);
bool app_rtos_crash_clear(void);

/* Stage 8A: A/B 分区状态观测、切槽与救援入口 */
void app_rtos_ota_print_info(void);
bool app_rtos_ota_switch_slot(uint32_t target_slot, bool pending_verify);
bool app_rtos_ota_set_devcrc(uint32_t target_slot);
void app_rtos_ota_enter_rescue(void);

/* Step 5: CAN1 周期遥测开关与状态监控 */
void app_rtos_can_set_stream(bool enable);
bool app_rtos_can_get_stream(void);
void app_rtos_can_print_status(void);

#endif /* APP_RTOS_H */
