#include "bsp_io.h"
#include "main.h"

/* 按键消抖状态：记录上一次稳定状态，产生单次按下脉冲（松手后才允许下次触发） */
static uint8_t s_key_prev_raw = 0U;
static uint8_t s_key_stable = 0U;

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

void bsp_beep_on(void)
{
  /* 原理图 PF8 经 S8050 NPN 三极管驱动：高电平导通发声 */
  HAL_GPIO_WritePin(BEEP_GPIO_Port, BEEP_Pin, GPIO_PIN_SET);
}

void bsp_beep_off(void)
{
  HAL_GPIO_WritePin(BEEP_GPIO_Port, BEEP_Pin, GPIO_PIN_RESET);
}

void bsp_beep_toggle(void)
{
  HAL_GPIO_TogglePin(BEEP_GPIO_Port, BEEP_Pin);
}

bool bsp_key_is_pressed(bsp_key_id_t id)
{
  /* KEY0(PE4)/KEY1(PE3)/KEY2(PE2) 上拉低有效；WK_UP(PA0) 下拉高有效 */
  if (id == BSP_KEY_0)
  {
    return (HAL_GPIO_ReadPin(KEY0_GPIO_Port, KEY0_Pin) == GPIO_PIN_RESET);
  }
  if (id == BSP_KEY_1)
  {
    return (HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_RESET);
  }
  if (id == BSP_KEY_2)
  {
    return (HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin) == GPIO_PIN_RESET);
  }
  if (id == BSP_KEY_WKUP)
  {
    return (HAL_GPIO_ReadPin(WK_UP_GPIO_Port, WK_UP_Pin) == GPIO_PIN_SET);
  }
  return false;
}

uint8_t bsp_key_poll_pressed_mask(void)
{
  uint8_t raw = 0U;
  if (bsp_key_is_pressed(BSP_KEY_0))
  {
    raw |= BSP_KEY_MASK_0;
  }
  if (bsp_key_is_pressed(BSP_KEY_1))
  {
    raw |= BSP_KEY_MASK_1;
  }
  if (bsp_key_is_pressed(BSP_KEY_2))
  {
    raw |= BSP_KEY_MASK_2;
  }
  if (bsp_key_is_pressed(BSP_KEY_WKUP))
  {
    raw |= BSP_KEY_MASK_WKUP;
  }

  /* 连续两次采样相同才视为稳定（配合 100 ms 轮询周期天然滤除机械抖动） */
  uint8_t new_stable = (uint8_t)((s_key_stable & (uint8_t)(~(raw ^ s_key_prev_raw))) |
                                 (raw & s_key_prev_raw));
  uint8_t rising_pressed = (uint8_t)(new_stable & (uint8_t)(~s_key_stable));

  s_key_prev_raw = raw;
  s_key_stable = new_stable;
  return rising_pressed;
}
