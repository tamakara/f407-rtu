#ifndef APP_ADC_H
#define APP_ADC_H

#include "bsp_adc.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  uint16_t raw_latest;
  uint16_t raw_avg;
  uint16_t raw_pp; /* 256 ms 统计窗口内的原始噪声峰峰值 (LSB) */
  uint16_t flt_latest;
  uint16_t flt_pp;    /* 256 ms 统计窗口内的 IIR 滤波后峰峰值 (LSB) */
  int32_t voltage_mv; /* 经两点线性标定后的电压 (mV) */
} app_adc_ch_data_t;

bool app_adc_init(void);
bool app_adc_poll(void);
bool app_adc_get_ch_data(uint8_t ch, app_adc_ch_data_t *out);
void app_adc_get_all(app_adc_ch_data_t out[BSP_ADC_CH_COUNT]);
bool app_adc_set_alpha(float alpha);
float app_adc_get_alpha(void);
bool app_adc_calib_fit(uint8_t ch, float x1, float mv1, float x2, float mv2);
bool app_adc_calib_reset(uint8_t ch);
bool app_adc_get_calib(uint8_t ch, float *k, float *b);

#endif /* APP_ADC_H */
