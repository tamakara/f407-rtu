#include "app_main.h"
#include "bsp_led.h"
#include "bsp_uart.h"
#include "main.h"

static uint32_t s_last_tick = 0U;
static uint32_t s_heartbeat_cnt = 0U;

void app_init(void)
{
  bsp_uart_init();
  bsp_led_off(BSP_LED_0);
  bsp_led_off(BSP_LED_1);

  bsp_uart_printf("\r\n========================================\r\n");
  bsp_uart_printf("[f407-rtu] Boot OK!\r\n");
  bsp_uart_printf("SYSCLK=%lu Hz, PCLK1=%lu Hz, PCLK2=%lu Hz\r\n",
                  (unsigned long)SystemCoreClock,
                  (unsigned long)HAL_RCC_GetPCLK1Freq(),
                  (unsigned long)HAL_RCC_GetPCLK2Freq());
  bsp_uart_printf("Echo test ready: type anything to verify RX/TX DMA.\r\n");
  bsp_uart_printf("========================================\r\n");

  s_last_tick = HAL_GetTick();
}

void app_loop(void)
{
  /* 1. 非阻塞回显测试：收到什么原样发回 */
  uint8_t rx_chunk[64];
  uint32_t n = bsp_uart_read(rx_chunk, sizeof(rx_chunk));
  if (n > 0U)
  {
    bsp_uart_write(rx_chunk, n);
  }

  /* 2. 非阻塞 1s 心跳（严禁在主循环里用 HAL_Delay 卡死） */
  uint32_t now = HAL_GetTick();
  if ((now - s_last_tick) >= 1000U)
  {
    s_last_tick = now;
    s_heartbeat_cnt++;
    bsp_led_toggle(BSP_LED_0);
    bsp_uart_printf("[tick %lu ms] heartbeat #%lu\r\n",
                    (unsigned long)now,
                    (unsigned long)s_heartbeat_cnt);
  }
}
