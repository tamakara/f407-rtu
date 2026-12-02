#include "bsp_led.h"
#include "main.h"

void bsp_led_on(bsp_led_id_t id)
{
  /* 普中麒麟 F407 板载 LED 低电平点亮 */
  if (id == BSP_LED_0)
  {
    HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_RESET);
  }
  else if (id == BSP_LED_1)
  {
    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
  }
}

void bsp_led_off(bsp_led_id_t id)
{
  if (id == BSP_LED_0)
  {
    HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_SET);
  }
  else if (id == BSP_LED_1)
  {
    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
  }
}

void bsp_led_toggle(bsp_led_id_t id)
{
  if (id == BSP_LED_0)
  {
    HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);
  }
  else if (id == BSP_LED_1)
  {
    HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
  }
}
