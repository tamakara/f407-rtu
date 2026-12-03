#ifndef BSP_ADC_H
#define BSP_ADC_H

#include <stdbool.h>
#include <stdint.h>

#define BSP_ADC_CH_COUNT 4U
#define BSP_ADC_HALF_SAMPLES 20U /* 20 × 1 ms = 精准 20 ms 半区周期 */

typedef void (*bsp_adc_notify_cb_t)(void);

typedef struct
{
  uint32_t ht_cnt;
  uint32_t tc_cnt;
  uint32_t overrun_cnt;
} bsp_adc_stats_t;

bool bsp_adc_init(void);
void bsp_adc_set_notify_cb(bsp_adc_notify_cb_t cb);
bool bsp_adc_fetch_half(uint16_t out_samples[BSP_ADC_HALF_SAMPLES][BSP_ADC_CH_COUNT]);
void bsp_adc_get_stats(bsp_adc_stats_t *stats);

#endif /* BSP_ADC_H */
