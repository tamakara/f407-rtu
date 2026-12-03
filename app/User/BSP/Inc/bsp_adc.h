#ifndef BSP_ADC_H
#define BSP_ADC_H

#include <stdbool.h>
#include <stdint.h>

#define BSP_ADC_CH_COUNT 4U
#define BSP_ADC_HALF_SAMPLES 16U

typedef struct
{
  uint32_t ht_cnt;
  uint32_t tc_cnt;
  uint32_t overrun_cnt;
} bsp_adc_stats_t;

bool bsp_adc_init(void);
bool bsp_adc_fetch_half(uint16_t out_samples[BSP_ADC_HALF_SAMPLES][BSP_ADC_CH_COUNT]);
void bsp_adc_get_stats(bsp_adc_stats_t *stats);

#endif /* BSP_ADC_H */
