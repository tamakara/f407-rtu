#include "app_cli.h"
#include "bsp_i2c.h"
#include "bsp_led.h"
#include "bsp_uart.h"
#include "cli_shell.h"
#include "drv_at24c02.h"
#include "main.h"
#include <stdlib.h>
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
  bsp_uart_printf(
      "Clock   : SYSCLK=%lu Hz, PCLK1=%lu Hz, PCLK2=%lu Hz\r\n",
      (unsigned long)SystemCoreClock,
      (unsigned long)HAL_RCC_GetPCLK1Freq(),
      (unsigned long)HAL_RCC_GetPCLK2Freq());
  bsp_uart_printf("Uptime  : %lu ms\r\n", (unsigned long)HAL_GetTick());
  bsp_uart_printf(
      "UART    : rx_drop=%lu, tx_drop=%lu\r\n",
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

static int cmd_i2c(int argc, char *argv[])
{
  if (argc != 2)
  {
    bsp_uart_printf("Usage: i2c <scan|recover>\r\n");
    return -1;
  }

  if (strcmp(argv[1], "scan") == 0)
  {
    uint8_t found = 0U;
    bsp_uart_printf("Scanning I2C1 (7-bit 0x08..0x77)...\r\n");
    for (uint8_t addr = 0x08U; addr <= 0x77U; addr++)
    {
      if (bsp_i2c_is_ready(addr, 1U))
      {
        const char *hint = "";
        if (addr == 0x50U)
        {
          hint = " (24C02 EEPROM)";
        }
        else if (addr == 0x68U)
        {
          hint = " (MPU6050)";
        }
        else if (addr == 0x1AU)
        {
          hint = " (WM8978 Audio)";
        }
        bsp_uart_printf("  Found: 0x%02X%s\r\n", addr, hint);
        found++;
      }
    }
    bsp_uart_printf("Scan done, %u device(s) found.\r\n", found);
    return 0;
  }

  if (strcmp(argv[1], "recover") == 0)
  {
    bsp_i2c_bus_recover();
    bsp_uart_printf("I2C1 9-SCL bus recovery done.\r\n");
    return 0;
  }

  bsp_uart_printf("Usage: i2c <scan|recover>\r\n");
  return -1;
}

static int cmd_eeprom(int argc, char *argv[])
{
  if (argc >= 2 && strcmp(argv[1], "test") == 0)
  {
    /* 从跨页地址 0x05 写入 16 字节（同时跨越 0x08 与 0x10 两个 8 字节页边界） */
    const uint8_t test_addr = 0x05U;
    const uint8_t guard_before[5] = {0xAAU, 0x55U, 0xAAU, 0x55U, 0xAAU};
    const uint8_t write_data[16] = "F407-RTU-24C02!!";
    uint8_t guard_check[5] = {0};
    uint8_t read_back[16] = {0};

    if (!drv_at24c02_write(0x00U, guard_before, sizeof(guard_before)))
    {
      bsp_uart_printf("EEPROM FAIL: write guard failed\r\n");
      return -1;
    }
    if (!drv_at24c02_write(test_addr, write_data, sizeof(write_data)))
    {
      bsp_uart_printf("EEPROM FAIL: cross-page write failed\r\n");
      return -1;
    }
    if (!drv_at24c02_read(0x00U, guard_check, sizeof(guard_check)) ||
        !drv_at24c02_read(test_addr, read_back, sizeof(read_back)))
    {
      bsp_uart_printf("EEPROM FAIL: read back failed\r\n");
      return -1;
    }

    if (memcmp(guard_before, guard_check, sizeof(guard_before)) != 0)
    {
      bsp_uart_printf("EEPROM FAIL: page wrap-around corrupted 0x00..0x04!\r\n");
      return -1;
    }
    if (memcmp(write_data, read_back, sizeof(write_data)) != 0)
    {
      bsp_uart_printf("EEPROM FAIL: data mismatch!\r\n");
      return -1;
    }

    bsp_uart_printf("EEPROM PASS: 16B cross-page write@0x%02X verified (guard intact)\r\n",
                    test_addr);
    return 0;
  }

  if (argc == 4 && strcmp(argv[1], "read") == 0)
  {
    unsigned long addr = strtoul(argv[2], NULL, 0);
    unsigned long len = strtoul(argv[3], NULL, 0);
    if (len == 0UL || len > 64UL || (addr + len) > AT24C02_TOTAL_SIZE)
    {
      bsp_uart_printf("Invalid range (addr+len <= 256, len 1..64)\r\n");
      return -1;
    }

    uint8_t buf[64];
    if (!drv_at24c02_read((uint8_t)addr, buf, (uint16_t)len))
    {
      bsp_uart_printf("EEPROM read failed\r\n");
      return -1;
    }

    bsp_uart_printf("EEPROM[0x%02lX..0x%02lX]:", addr, addr + len - 1UL);
    for (unsigned long i = 0UL; i < len; i++)
    {
      if ((i % 16UL) == 0UL)
      {
        bsp_uart_printf("\r\n  ");
      }
      bsp_uart_printf("%02X ", buf[i]);
    }
    bsp_uart_printf("\r\n");
    return 0;
  }

  bsp_uart_printf("Usage: eeprom test | eeprom read <addr> <len>\r\n");
  return -1;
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
    {"i2c", "I2C1 tools: i2c <scan|recover>", cmd_i2c},
    {"eeprom", "24C02 tools: eeprom test | read <addr> <len>", cmd_eeprom},
    {"reboot", "Trigger software reset", cmd_reboot},
};

void app_cli_init(void)
{
  (void)cli_init(
      &s_cli,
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
