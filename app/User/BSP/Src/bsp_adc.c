#include "bsp_adc.h"
#include "adc.h"
#include "tim.h"
#include <string.h>

#define BSP_ADC_TOTAL_SAMPLES (BSP_ADC_HALF_SAMPLES * 2U)
#define BSP_ADC_DMA_WORDS (BSP_ADC_TOTAL_SAMPLES * BSP_ADC_CH_COUNT)

/* 乒乓双缓冲：前半区 [0..15] 与后半区 [16..31]，每半区 16 组 × 4 通道 = 16 ms 样本 */
static uint16_t s_dma_buf[BSP_ADC_TOTAL_SAMPLES][BSP_ADC_CH_COUNT];

/* 0=无新数据, 1=前半区就绪, 2=后半区就绪 */
static volatile uint8_t s_ready_half = 0U;
static volatile uint32_t s_ht_cnt = 0U;
static volatile uint32_t s_tc_cnt = 0U;
static volatile uint32_t s_overrun_cnt = 0U;
static bsp_adc_notify_cb_t s_notify_cb = NULL;

void bsp_adc_set_notify_cb(bsp_adc_notify_cb_t cb)
{
  s_notify_cb = cb;
}

bool bsp_adc_init(void)
{
  memset(s_dma_buf, 0, sizeof(s_dma_buf));
  s_ready_half = 0U;
  s_ht_cnt = 0U;
  s_tc_cnt = 0U;
  s_overrun_cnt = 0U;

  /* 启动顺序铁律：先让 ADC1 + DMA2 就位，再打开 TIM3 1 kHz 发令枪 */
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_dma_buf, BSP_ADC_DMA_WORDS) != HAL_OK)
  {
    return false;
  }

  if (HAL_TIM_Base_Start(&htim3) != HAL_OK)
  {
    return false;
  }

  return true;
}

bool bsp_adc_fetch_half(uint16_t out_samples[BSP_ADC_HALF_SAMPLES][BSP_ADC_CH_COUNT])
{
  if (out_samples == NULL)
  {
    return false;
  }

  /* 极短临界区原子取走并清零就绪标志 */
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  uint8_t half = s_ready_half;
  s_ready_half = 0U;
  __set_PRIMASK(primask);

  if (half == 0U)
  {
    return false;
  }

  /* 此时 DMA 正在写另一半区，拷贝刚满的这 128 字节安全无撕裂 */
  uint32_t start_row = (half == 1U) ? 0U : BSP_ADC_HALF_SAMPLES;
  memcpy(out_samples, &s_dma_buf[start_row][0], sizeof(s_dma_buf) / 2U);
  return true;
}

void bsp_adc_get_stats(bsp_adc_stats_t *stats)
{
  if (stats == NULL)
  {
    return;
  }

  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  stats->ht_cnt = s_ht_cnt;
  stats->tc_cnt = s_tc_cnt;
  stats->overrun_cnt = s_overrun_cnt;
  __set_PRIMASK(primask);
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc != &hadc1)
  {
    return;
  }

  if (s_ready_half != 0U)
  {
    s_overrun_cnt++;
  }
  s_ready_half = 1U;
  s_ht_cnt++;

  if (s_notify_cb != NULL)
  {
    s_notify_cb();
  }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc != &hadc1)
  {
    return;
  }

  if (s_ready_half != 0U)
  {
    s_overrun_cnt++;
  }
  s_ready_half = 2U;
  s_tc_cnt++;

  if (s_notify_cb != NULL)
  {
    s_notify_cb();
  }
}
