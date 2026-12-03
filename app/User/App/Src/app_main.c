#include "app_main.h"
#include "app_adc.h"
#include "app_cli.h"
#include "bsp_led.h"
#include "bsp_uart.h"
#include "drv_spi_flash.h"
#include "main.h"

static uint32_t s_last_tick = 0U;

void app_init(void)
{
  bsp_uart_init();
  (void)drv_spi_flash_init();
  (void)app_adc_init();
  bsp_led_off(BSP_LED_0);
  bsp_led_off(BSP_LED_1);

  bsp_uart_printf("\r\n========================================\r\n");
  bsp_uart_printf("[f407-rtu] Boot OK! Type 'help' for CLI.\r\n");
  bsp_uart_printf("========================================\r\n");

  app_cli_init();
  s_last_tick = HAL_GetTick();
}

void app_loop(void)
{
  /* 1. 非阻塞轮询 ADC 双缓冲采集与滤波 */
  app_adc_poll();

  /* 2. 非阻塞轮询串口输入，喂给 CLI Shell */
  app_cli_poll();

  /* 3. LED0 1Hz 心跳指示（非阻塞） */
  uint32_t now = HAL_GetTick();
  if ((now - s_last_tick) >= 1000U)
  {
    s_last_tick = now;
    bsp_led_toggle(BSP_LED_0);
  }
}
