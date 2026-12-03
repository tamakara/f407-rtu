#include "bsp_timer.h"
#include "tim.h"

void bsp_timer_us_init(void)
{
  /* TIM2 已在 CubeMX 配为 1 MHz (PSC=83) 32 位自由向上计数，1 tick = 1 us */
  __HAL_TIM_SET_COUNTER(&htim2, 0U);
  (void)HAL_TIM_Base_Start(&htim2);
}

uint32_t bsp_timer_get_us(void)
{
  return __HAL_TIM_GET_COUNTER(&htim2);
}
