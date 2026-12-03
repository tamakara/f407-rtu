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

#endif /* APP_RTOS_H */
