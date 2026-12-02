#include "app_cli.h"
#include "bsp_led.h"
#include "bsp_uart.h"
#include "cli_shell.h"
#include "main.h"
#include <string.h>

static cli_shell_t s_cli;

static int cmd_help(int argc, char *argv[])
{
  (void)argc;
  (void)argv;
  cli_print_help(&s_cli);
  return 0;
}

static int cmd_info(int argc, char *argv[])
{
  (void)argc;
  (void)argv;
  bsp_uart_printf("Device  : f407-rtu (STM32F407ZGT6)\r\n");
  bsp_uart_printf("Build   : %s %s\r\n", __DATE__, __TIME__);
  bsp_uart_printf("Clock   : SYSCLK=%lu Hz, PCLK1=%lu Hz, PCLK2=%lu Hz\r\n",
                  (unsigned long)SystemCoreClock,
                  (unsigned long)HAL_RCC_GetPCLK1Freq(),
                  (unsigned long)HAL_RCC_GetPCLK2Freq());
  bsp_uart_printf("Uptime  : %lu ms\r\n", (unsigned long)HAL_GetTick());
  bsp_uart_printf("UART    : rx_drop=%lu, tx_drop=%lu\r\n",
                  (unsigned long)bsp_uart_get_rx_drop_count(),
                  (unsigned long)bsp_uart_get_tx_drop_count());
  return 0;
}

static int cmd_led(int argc, char *argv[])
{
  if (argc != 3)
  {
    bsp_uart_printf("Usage: led <0|1> <on|off|toggle>\r\n");
    return -1;
  }

  bsp_led_id_t id;
  if (strcmp(argv[1], "0") == 0)
  {
    id = BSP_LED_0;
  }
  else if (strcmp(argv[1], "1") == 0)
  {
    id = BSP_LED_1;
  }
  else
  {
    bsp_uart_printf("Invalid LED id (use 0 or 1)\r\n");
    return -1;
  }

  if (strcmp(argv[2], "on") == 0)
  {
    bsp_led_on(id);
  }
  else if (strcmp(argv[2], "off") == 0)
  {
    bsp_led_off(id);
  }
  else if (strcmp(argv[2], "toggle") == 0)
  {
    bsp_led_toggle(id);
  }
  else
  {
    bsp_uart_printf("Invalid action (use on|off|toggle)\r\n");
    return -1;
  }

  bsp_uart_printf("LED%s -> %s OK\r\n", argv[1], argv[2]);
  return 0;
}

static int cmd_reboot(int argc, char *argv[])
{
  (void)argc;
  (void)argv;
  bsp_uart_printf("Rebooting...\r\n");
  HAL_Delay(20U); /* 等待 DMA 将重启提示发完 */
  NVIC_SystemReset();
  return 0;
}

static const cli_cmd_t s_cmd_table[] = {
    {"help", "Show all commands", cmd_help},
    {"info", "Show clocks, uptime and UART drop stats", cmd_info},
    {"led", "Control LED: led <0|1> <on|off|toggle>", cmd_led},
    {"reboot", "Trigger software reset", cmd_reboot},
};

void app_cli_init(void)
{
  (void)cli_init(&s_cli,
                 s_cmd_table,
                 sizeof(s_cmd_table) / sizeof(s_cmd_table[0]),
                 bsp_uart_printf,
                 "rtu> ");
}

void app_cli_poll(void)
{
  uint8_t buf[32];
  uint32_t n = bsp_uart_read(buf, sizeof(buf));
  for (uint32_t i = 0U; i < n; i++)
  {
    cli_feed_byte(&s_cli, buf[i]);
  }
}
