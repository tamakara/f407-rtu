#include "app_adc.h"
#include "signal_proc.h"
#include <stddef.h>

#define APP_ADC_DEFAULT_ALPHA 0.08f
#define APP_ADC_DEFAULT_VREF_MV 3300.0f
#define APP_ADC_MAX_CODE 4095.0f
#define APP_ADC_PP_WINDOW_BLOCKS 15U /* 15 × 20 ms = 300 ms 统计一次噪声峰峰值 */

typedef struct
{
  iir_lpf_t lpf;
  linear_calib_t calib;
  app_adc_ch_data_t data;
  uint16_t win_raw_min;
  uint16_t win_raw_max;
  uint16_t win_flt_min;
  uint16_t win_flt_max;
  uint32_t win_raw_sum;
  uint16_t win_sample_cnt;
  uint8_t win_block_cnt;
} app_adc_ch_ctx_t;

static app_adc_ch_ctx_t s_ch[BSP_ADC_CH_COUNT];
static float s_alpha = APP_ADC_DEFAULT_ALPHA;

static void ch_window_reset(app_adc_ch_ctx_t *ctx)
{
  ctx->win_raw_min = 0xFFFFU;
  ctx->win_raw_max = 0U;
  ctx->win_flt_min = 0xFFFFU;
  ctx->win_flt_max = 0U;
  ctx->win_raw_sum = 0U;
  ctx->win_sample_cnt = 0U;
  ctx->win_block_cnt = 0U;
}

static uint16_t float_to_u16_clamp(float val)
{
  if (val <= 0.0f)
  {
    return 0U;
  }
  if (val >= APP_ADC_MAX_CODE)
  {
    return (uint16_t)APP_ADC_MAX_CODE;
  }
  return (uint16_t)(val + 0.5f);
}

bool app_adc_init(void)
{
  float default_k = APP_ADC_DEFAULT_VREF_MV / APP_ADC_MAX_CODE;
  s_alpha = APP_ADC_DEFAULT_ALPHA;

  for (uint8_t ch = 0U; ch < BSP_ADC_CH_COUNT; ch++)
  {
    (void)iir_lpf_init(&s_ch[ch].lpf, s_alpha);
    linear_calib_init(&s_ch[ch].calib, default_k, 0.0f);
    s_ch[ch].data.raw_latest = 0U;
    s_ch[ch].data.raw_avg = 0U;
    s_ch[ch].data.raw_pp = 0U;
    s_ch[ch].data.flt_latest = 0U;
    s_ch[ch].data.flt_pp = 0U;
    s_ch[ch].data.voltage_mv = 0;
    ch_window_reset(&s_ch[ch]);
  }

  return bsp_adc_init();
}

bool app_adc_poll(void)
{
  uint16_t samples[BSP_ADC_HALF_SAMPLES][BSP_ADC_CH_COUNT];
  if (!bsp_adc_fetch_half(samples))
  {
    return false;
  }

  for (uint8_t ch = 0U; ch < BSP_ADC_CH_COUNT; ch++)
  {
    app_adc_ch_ctx_t *ctx = &s_ch[ch];
    float last_flt = 0.0f;

    for (uint8_t i = 0U; i < BSP_ADC_HALF_SAMPLES; i++)
    {
      uint16_t raw = samples[i][ch];
      last_flt = iir_lpf_update(&ctx->lpf, (float)raw);
      uint16_t flt_u16 = float_to_u16_clamp(last_flt);

      if (raw < ctx->win_raw_min)
      {
        ctx->win_raw_min = raw;
      }
      if (raw > ctx->win_raw_max)
      {
        ctx->win_raw_max = raw;
      }
      if (flt_u16 < ctx->win_flt_min)
      {
        ctx->win_flt_min = flt_u16;
      }
      if (flt_u16 > ctx->win_flt_max)
      {
        ctx->win_flt_max = flt_u16;
      }

      ctx->win_raw_sum += raw;
      ctx->win_sample_cnt++;
      ctx->data.raw_latest = raw;
    }

    ctx->data.flt_latest = float_to_u16_clamp(last_flt);
    float mv = linear_calib_apply(&ctx->calib, last_flt);
    ctx->data.voltage_mv = (mv >= 0.0f) ? (int32_t)(mv + 0.5f) : (int32_t)(mv - 0.5f);

    ctx->win_block_cnt++;
    if (ctx->win_block_cnt >= APP_ADC_PP_WINDOW_BLOCKS)
    {
      ctx->data.raw_avg = (uint16_t)(ctx->win_raw_sum / ctx->win_sample_cnt);
      ctx->data.raw_pp = (uint16_t)(ctx->win_raw_max - ctx->win_raw_min);
      ctx->data.flt_pp = (uint16_t)(ctx->win_flt_max - ctx->win_flt_min);
      ch_window_reset(ctx);
    }
  }

  return true;
}

bool app_adc_get_ch_data(uint8_t ch, app_adc_ch_data_t *out)
{
  if (ch >= BSP_ADC_CH_COUNT || out == NULL)
  {
    return false;
  }
  *out = s_ch[ch].data;
  return true;
}

void app_adc_get_all(app_adc_ch_data_t out[BSP_ADC_CH_COUNT])
{
  if (out == NULL)
  {
    return;
  }
  for (uint8_t ch = 0U; ch < BSP_ADC_CH_COUNT; ch++)
  {
    out[ch] = s_ch[ch].data;
  }
}

bool app_adc_set_alpha(float alpha)
{
  for (uint8_t ch = 0U; ch < BSP_ADC_CH_COUNT; ch++)
  {
    if (!iir_lpf_set_alpha(&s_ch[ch].lpf, alpha))
    {
      return false;
    }
  }
  s_alpha = alpha;
  return true;
}

float app_adc_get_alpha(void)
{
  return s_alpha;
}

bool app_adc_calib_fit(uint8_t ch, float x1, float mv1, float x2, float mv2)
{
  if (ch >= BSP_ADC_CH_COUNT)
  {
    return false;
  }
  return linear_calib_fit(&s_ch[ch].calib, x1, mv1, x2, mv2);
}

bool app_adc_calib_reset(uint8_t ch)
{
  if (ch >= BSP_ADC_CH_COUNT)
  {
    return false;
  }
  linear_calib_init(&s_ch[ch].calib, APP_ADC_DEFAULT_VREF_MV / APP_ADC_MAX_CODE, 0.0f);
  return true;
}

bool app_adc_get_calib(uint8_t ch, float *k, float *b)
{
  if (ch >= BSP_ADC_CH_COUNT || k == NULL || b == NULL)
  {
    return false;
  }
  *k = s_ch[ch].calib.k;
  *b = s_ch[ch].calib.b;
  return true;
}
