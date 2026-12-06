#include "app_cli.h"
#include "app_adc.h"
#include "app_modbus_rtu.h"
#include "app_modbus_tcp.h"
#include "app_rtos.h"
#include "boot_meta.h"
#include "bsp_adc.h"
#include "bsp_can.h"
#include "bsp_rs485.h"
#include "modbus_reg.h"
#include "bsp_i2c.h"
#include "bsp_io.h"
#include "bsp_uart.h"
#include "bsp_wdg.h"
#include "cli_shell.h"
#include "drv_i2c_eeprom.h"
#include "drv_spi_flash.h"
#include "lwip.h"
#include "lwip/ip4_addr.h"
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
  bsp_uart_printf(
      "Firmware: Slot %c (%s, VTOR=0x%08lX)\r\n",
      (APP_SLOT_ID == BOOT_SLOT_B) ? 'B' : 'A',
      APP_FW_VER_STR,
      (unsigned long)SCB->VTOR);
  bsp_uart_printf("Build   : %s %s\r\n", __DATE__, __TIME__);
  bsp_uart_printf(
      "Clock   : SYSCLK=%lu Hz, PCLK1=%lu Hz, PCLK2=%lu Hz\r\n",
      (unsigned long)SystemCoreClock,
      (unsigned long)HAL_RCC_GetPCLK1Freq(),
      (unsigned long)HAL_RCC_GetPCLK2Freq());
  bsp_uart_printf("Uptime  : %lu ms\r\n", (unsigned long)HAL_GetTick());
  bsp_uart_printf("Reset   : %s (CSR=0x%08lX)\r\n",
                  bsp_wdg_reset_cause_str(bsp_wdg_get_reset_cause()),
                  (unsigned long)bsp_wdg_get_raw_csr());
  bsp_uart_printf("FSM     : %s\r\n", app_rtos_get_fsm_state_str());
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
          hint = " (24C02N EEPROM)";
        }
        else if (addr >= 0x51U && addr <= 0x57U)
        {
          hint = " (24C02N alias)";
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
    /* 从跨页地址 0x05 写入 16 字节（同时跨越 0x08 与 0x10 两个 8 字节页边界）
     */
    const uint8_t test_addr = 0x05U;
    const uint8_t guard_before[5] = {0xAAU, 0x55U, 0xAAU, 0x55U, 0xAAU};
    const uint8_t write_data[16] = "F407-RTU-24C02!!";
    uint8_t guard_check[5] = {0};
    uint8_t read_back[16] = {0};

    if (!drv_i2c_eeprom_write(0x00U, guard_before, sizeof(guard_before)))
    {
      bsp_uart_printf("EEPROM FAIL: write guard failed\r\n");
      return -1;
    }
    if (!drv_i2c_eeprom_write(test_addr, write_data, sizeof(write_data)))
    {
      bsp_uart_printf("EEPROM FAIL: cross-page write failed\r\n");
      return -1;
    }
    if (!drv_i2c_eeprom_read(0x00U, guard_check, sizeof(guard_check)) ||
        !drv_i2c_eeprom_read(test_addr, read_back, sizeof(read_back)))
    {
      bsp_uart_printf("EEPROM FAIL: read back failed\r\n");
      return -1;
    }

    if (memcmp(guard_before, guard_check, sizeof(guard_before)) != 0)
    {
      bsp_uart_printf(
          "EEPROM FAIL: page wrap-around corrupted 0x00..0x04!\r\n");
      return -1;
    }
    if (memcmp(write_data, read_back, sizeof(write_data)) != 0)
    {
      bsp_uart_printf("EEPROM FAIL: data mismatch!\r\n");
      return -1;
    }

    bsp_uart_printf(
        "EEPROM PASS: 16B cross-page write@0x%02X verified (guard intact)\r\n",
        test_addr);
    return 0;
  }

  if (argc == 4 && strcmp(argv[1], "read") == 0)
  {
    unsigned long addr = strtoul(argv[2], NULL, 0);
    unsigned long len = strtoul(argv[3], NULL, 0);
    if (len == 0UL || len > 64UL || (addr + len) > I2C_EEPROM_TOTAL_SIZE)
    {
      bsp_uart_printf("Invalid range (addr+len <= 256, len 1..64)\r\n");
      return -1;
    }

    uint8_t buf[64];
    if (!drv_i2c_eeprom_read((uint8_t)addr, buf, (uint16_t)len))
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

static int cmd_flash(int argc, char *argv[])
{
  if (argc == 2 && strcmp(argv[1], "id") == 0)
  {
    uint8_t id[3] = {0};
    if (!drv_spi_flash_read_jedec_id(id))
    {
      bsp_uart_printf("FLASH FAIL: SPI read JEDEC ID failed\r\n");
      return -1;
    }

    const char *mfr = "Unknown";
    if (id[0] == 0xEFU)
    {
      mfr = "Winbond (W25Qxx)";
    }
    else if (id[0] == 0xC8U)
    {
      mfr = "GigaDevice (GD25Qxx)";
    }
    else if (id[0] == 0x68U)
    {
      mfr = "Boya (BY25Qxx)";
    }
    else if (id[0] == 0x5EU)
    {
      mfr = "Zbit (ZB25VQxx)";
    }
    else if (id[0] == 0x85U)
    {
      mfr = "Puya (P25Qxx)";
    }
    else if (id[0] == 0x52U)
    {
      mfr = "RC25Qxx (Compatible)";
    }
    else if (id[0] == 0x20U)
    {
      mfr = "XMC/Micron";
    }
    else if (id[0] == 0xBAU || id[0] == 0x0BU)
    {
      mfr = "XTX/Compatible";
    }

    uint32_t cap_bytes = (id[2] >= 10U && id[2] <= 28U) ? (1UL << id[2]) : 0UL;
    bsp_uart_printf(
        "JEDEC ID : %02X %02X %02X (%s)\r\n",
        id[0],
        id[1],
        id[2],
        mfr);
    if (cap_bytes >= (1024UL * 1024UL))
    {
      bsp_uart_printf(
          "Capacity : %lu MB (%lu bytes)\r\n",
          (unsigned long)(cap_bytes / (1024UL * 1024UL)),
          (unsigned long)cap_bytes);
    }
    else
    {
      bsp_uart_printf(
          "Capacity : %lu bytes (raw cap=0x%02X)\r\n",
          (unsigned long)cap_bytes,
          id[2]);
    }
    return 0;
  }

  if (argc == 2 && strcmp(argv[1], "test") == 0)
  {
    /* 使用尾部预留测试扇区，跨 256 字节页边界 0x00FF0100 写入 300 字节 */
    const uint32_t sector_addr = 0x00FF0000UL;
    const uint32_t test_addr = 0x00FF00C0UL;
    static uint8_t tx_buf[300];
    static uint8_t rx_buf[300];
    uint8_t guard[16];

    uint32_t t0 = HAL_GetTick();
    if (!drv_spi_flash_erase_sector_4k(sector_addr))
    {
      bsp_uart_printf("FLASH FAIL: 4KB sector erase failed\r\n");
      return -1;
    }
    uint32_t erase_ms = HAL_GetTick() - t0;

    /* 验证擦除后全为 0xFF */
    if (!drv_spi_flash_read(test_addr, rx_buf, sizeof(rx_buf)))
    {
      bsp_uart_printf("FLASH FAIL: post-erase read failed\r\n");
      return -1;
    }
    for (uint32_t i = 0U; i < sizeof(rx_buf); i++)
    {
      if (rx_buf[i] != 0xFFU)
      {
        bsp_uart_printf(
            "FLASH FAIL: not 0xFF after erase at offset %lu (0x%02X)\r\n",
            (unsigned long)i,
            rx_buf[i]);
        return -1;
      }
    }

    for (uint32_t i = 0U; i < sizeof(tx_buf); i++)
    {
      tx_buf[i] = (uint8_t)((i * 7U + 0x35U) & 0xFFU);
    }

    uint32_t t1 = HAL_GetTick();
    if (!drv_spi_flash_write(test_addr, tx_buf, sizeof(tx_buf)))
    {
      bsp_uart_printf("FLASH FAIL: cross-page write failed\r\n");
      return -1;
    }
    uint32_t write_ms = HAL_GetTick() - t1;

    if (!drv_spi_flash_read(sector_addr, guard, sizeof(guard)) ||
        !drv_spi_flash_read(test_addr, rx_buf, sizeof(rx_buf)))
    {
      bsp_uart_printf("FLASH FAIL: verify read failed\r\n");
      return -1;
    }

    /* 检查页首 0x00FF0000..0x00FF000F 未被页回绕踩坏 */
    for (uint32_t i = 0U; i < sizeof(guard); i++)
    {
      if (guard[i] != 0xFFU)
      {
        bsp_uart_printf(
            "FLASH FAIL: page wrap-around corrupted sector head!\r\n");
        return -1;
      }
    }

    if (memcmp(tx_buf, rx_buf, sizeof(tx_buf)) != 0)
    {
      bsp_uart_printf("FLASH FAIL: 300B read-back mismatch!\r\n");
      return -1;
    }

    bsp_uart_printf(
        "FLASH PASS: erase4K=%lu ms, write300B(cross-256B-page)=%lu ms, "
        "verified OK!\r\n",
        (unsigned long)erase_ms,
        (unsigned long)write_ms);
    return 0;
  }

  if (argc == 4 && strcmp(argv[1], "read") == 0)
  {
    unsigned long addr = strtoul(argv[2], NULL, 0);
    unsigned long len = strtoul(argv[3], NULL, 0);
    if (len == 0UL || len > 64UL)
    {
      bsp_uart_printf("Invalid len (1..64)\r\n");
      return -1;
    }

    uint8_t buf[64];
    if (!drv_spi_flash_read((uint32_t)addr, buf, (uint32_t)len))
    {
      bsp_uart_printf("FLASH read failed\r\n");
      return -1;
    }

    bsp_uart_printf("FLASH[0x%06lX..0x%06lX]:", addr, addr + len - 1UL);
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

  bsp_uart_printf("Usage: flash id | flash test | flash read <addr> <len>\r\n");
  return -1;
}

static void cli_print_fixed3(const char *label, float val)
{
  int32_t scaled = (val >= 0.0f) ? (int32_t)(val * 1000.0f + 0.5f) : (int32_t)(val * 1000.0f - 0.5f);
  const char *sign = (scaled < 0) ? "-" : "";
  uint32_t abs_val = (scaled < 0) ? (uint32_t)(-scaled) : (uint32_t)scaled;
  bsp_uart_printf("%s%s%lu.%03lu",
                  label,
                  sign,
                  (unsigned long)(abs_val / 1000UL),
                  (unsigned long)(abs_val % 1000UL));
}

static int cmd_adc(int argc, char *argv[])
{
  if (argc == 3 && strcmp(argv[1], "alpha") == 0)
  {
    float alpha = strtof(argv[2], NULL);
    if (!app_adc_set_alpha(alpha))
    {
      bsp_uart_printf("Invalid alpha (valid range: 0.001 ~ 1.000)\r\n");
      return -1;
    }
    modbus_reg_sync_holding(
        MB_HR_IIR_ALPHA_X1000,
        (uint16_t)(app_adc_get_alpha() * 1000.0f + 0.5f));
    cli_print_fixed3("IIR alpha set to ", app_adc_get_alpha());
    bsp_uart_printf("\r\n");
    return 0;
  }

  if (argc == 1 || (argc == 2 && strcmp(argv[1], "status") == 0))
  {
    static const char *const ch_names[BSP_ADC_CH_COUNT] = {
        "CH0(PA5/AD1)", "CH1(PA6/LS1)", "CH2(MCU_T)  ", "CH3(VREFINT)"};
    bsp_adc_stats_t st = {0};
    bsp_adc_get_stats(&st);

    cli_print_fixed3("ADC1 @ 1kHz DMA Double-Buffer | IIR alpha=", app_adc_get_alpha());
    bsp_uart_printf(" | HT=%lu TC=%lu OVR=%lu\r\n",
                    (unsigned long)st.ht_cnt,
                    (unsigned long)st.tc_cnt,
                    (unsigned long)st.overrun_cnt);
    bsp_uart_printf("Channel       RawAvg   IIR    RawPP   FltPP   Voltage(mV)\r\n");

    app_rtos_snapshot_t snap = {0};
    bool has_snap = app_rtos_get_latest_snapshot(&snap);
    app_adc_ch_data_t ch_data[BSP_ADC_CH_COUNT] = {0};

    for (uint8_t ch = 0U; ch < BSP_ADC_CH_COUNT; ch++)
    {
      if (has_snap)
      {
        ch_data[ch] = snap.ch[ch];
      }
      else
      {
        (void)app_adc_get_ch_data(ch, &ch_data[ch]);
      }
      bsp_uart_printf("%s  %4u   %4u    %4u    %4u    %5ld mV\r\n",
                      ch_names[ch],
                      ch_data[ch].raw_avg,
                      ch_data[ch].flt_latest,
                      ch_data[ch].raw_pp,
                      ch_data[ch].flt_pp,
                      (long)ch_data[ch].voltage_mv);
    }

    /* 利用 STM32F407 出厂校准值换算实测 VDDA 与 MCU 结温 */
    uint16_t vref_cal = *(const volatile uint16_t *)0x1FFF7A2AUL;
    uint16_t ts_cal1  = *(const volatile uint16_t *)0x1FFF7A2CUL; /* 30 C @ 3.3V */
    uint16_t ts_cal2  = *(const volatile uint16_t *)0x1FFF7A2EUL; /* 110 C @ 3.3V */
    uint32_t vdda_mv = 3300UL;
    if (ch_data[3].flt_latest > 0U)
    {
      if (vref_cal > 1000U && vref_cal < 2000U)
      {
        vdda_mv = (3300UL * (uint32_t)vref_cal) / (uint32_t)ch_data[3].flt_latest;
      }
      else
      {
        vdda_mv = (1210UL * 4095UL) / (uint32_t)ch_data[3].flt_latest;
      }
    }

    int32_t temp_x10 = 0;
    if (ts_cal2 > ts_cal1 && ts_cal1 > 100U && ts_cal2 < 4000U)
    {
      int32_t raw_t_3v3 = (int32_t)(((uint32_t)ch_data[2].flt_latest * vdda_mv) / 3300UL);
      temp_x10 = 300 + ((raw_t_3v3 - (int32_t)ts_cal1) * 800) / ((int32_t)ts_cal2 - (int32_t)ts_cal1);
    }
    else
    {
      temp_x10 = 250 + ((ch_data[2].voltage_mv - 760) * 100) / 25;
    }
    int32_t t_int = temp_x10 / 10;
    int32_t t_dec = (temp_x10 < 0) ? -(temp_x10 % 10) : (temp_x10 % 10);
    bsp_uart_printf("Derived : VDDA = %lu mV (VREFINT_CAL=%u) | MCU Temp = %ld.%ld C\r\n",
                    (unsigned long)vdda_mv,
                    (unsigned)vref_cal,
                    (long)t_int,
                    (long)t_dec);
    return 0;
  }

  bsp_uart_printf("Usage: adc | adc alpha <0.001~1.0>\r\n");
  return -1;
}

static int cmd_calib(int argc, char *argv[])
{
  if (argc == 2 && strcmp(argv[1], "show") == 0)
  {
    for (uint8_t ch = 0U; ch < BSP_ADC_CH_COUNT; ch++)
    {
      float k = 0.0f;
      float b = 0.0f;
      (void)app_adc_get_calib(ch, &k, &b);
      bsp_uart_printf("CH%u: ", ch);
      cli_print_fixed3("k=", k);
      cli_print_fixed3(" mV/LSB, b=", b);
      bsp_uart_printf(" mV\r\n");
    }
    return 0;
  }

  if (argc == 3 && strcmp(argv[1], "reset") == 0)
  {
    unsigned long ch = strtoul(argv[2], NULL, 0);
    if (!app_adc_calib_reset((uint8_t)ch))
    {
      bsp_uart_printf("Invalid channel (0..3)\r\n");
      return -1;
    }
    bsp_uart_printf("CH%lu calibration reset to default (3300mV / 4095).\r\n", ch);
    return 0;
  }

  if (argc == 6)
  {
    unsigned long ch = strtoul(argv[1], NULL, 0);
    float x1 = strtof(argv[2], NULL);
    float mv1 = strtof(argv[3], NULL);
    float x2 = strtof(argv[4], NULL);
    float mv2 = strtof(argv[5], NULL);

    if (!app_adc_calib_fit((uint8_t)ch, x1, mv1, x2, mv2))
    {
      bsp_uart_printf("Calibration failed (check ch 0..3 and x1 != x2)\r\n");
      return -1;
    }

    float k = 0.0f;
    float b = 0.0f;
    (void)app_adc_get_calib((uint8_t)ch, &k, &b);
    bsp_uart_printf("CH%lu calibrated: ", ch);
    cli_print_fixed3("k=", k);
    cli_print_fixed3(" mV/LSB, b=", b);
    bsp_uart_printf(" mV\r\n");
    return 0;
  }

  bsp_uart_printf("Usage: calib show | calib reset <ch> | calib <ch> <x1> <mv1> <x2> <mv2>\r\n");
  return -1;
}

static int cmd_ps(int argc, char *argv[])
{
  (void)argc;
  (void)argv;
  app_rtos_print_ps();
  return 0;
}

static __attribute__((noinline)) void trigger_intentional_hardfault(void)
{
  /* 故意读写未映射的非法 SRAM 空洞地址 0x20040000（F407 SRAM 止于 0x2001FFFF），
   * 触发精确总线错误（PRECISERR + BFARVALID）升级为 HardFault，便于 addr2line 精确指向本行 */
  volatile uint32_t *bad_ptr = (volatile uint32_t *)0x20040000UL;
  volatile uint32_t dummy = *bad_ptr;
  (void)dummy;
  __DSB();
}

static int cmd_fault(int argc, char *argv[])
{
  if (argc == 1 || (argc == 2 && strcmp(argv[1], "status") == 0))
  {
    app_rtos_fault_print_status();
    return 0;
  }

  if (argc == 2 && strcmp(argv[1], "transient") == 0)
  {
    app_rtos_fault_inject_transient();
    bsp_uart_printf("Injected TRANSIENT fault (watch FAULT -> RECOVER -> RUN).\r\n");
    return 0;
  }

  if (argc == 2 && strcmp(argv[1], "permanent") == 0)
  {
    app_rtos_fault_inject_permanent();
    bsp_uart_printf("Injected PERMANENT fault (will retry 3x then latch in FAULT).\r\n");
    return 0;
  }

  if (argc == 2 && strcmp(argv[1], "clear") == 0)
  {
    app_rtos_fault_clear();
    bsp_uart_printf("Fault manually cleared -> RUN.\r\n");
    return 0;
  }

  if (argc == 3 && strcmp(argv[1], "deadlock") == 0)
  {
    if (!app_rtos_fault_inject_deadlock(argv[2]))
    {
      bsp_uart_printf("Usage: fault deadlock <acq|comm|fsm|cli>\r\n");
      return -1;
    }
    bsp_uart_printf("Injecting deadlock into task_%s! Expect IWDG reset in ~2s...\r\n", argv[2]);
    return 0;
  }

  if (argc == 2 && strcmp(argv[1], "hardfault") == 0)
  {
    bsp_uart_printf("Triggering intentional HardFault (bad read @ 0x20040000)...\r\n");
    HAL_Delay(20U); /* 确保串口把提示发出后再崩溃 */
    trigger_intentional_hardfault();
    return 0;
  }

  bsp_uart_printf(
      "Usage: fault [status|transient|permanent|clear|deadlock <acq|comm|fsm|cli>|hardfault]\r\n");
  return -1;
}

static int cmd_crash(int argc, char *argv[])
{
  if (argc == 1 || (argc == 2 && strcmp(argv[1], "dump") == 0))
  {
    app_rtos_crash_dump();
    return 0;
  }

  if (argc == 2 && strcmp(argv[1], "clear") == 0)
  {
    if (app_rtos_crash_clear())
    {
      bsp_uart_printf("Crash black box erased.\r\n");
      return 0;
    }
    bsp_uart_printf("Crash black box erase failed.\r\n");
    return -1;
  }

  bsp_uart_printf("Usage: crash [dump|clear]\r\n");
  return -1;
}

static int cmd_net(int argc, char *argv[])
{
  extern struct netif gnetif;
  extern ETH_HandleTypeDef heth;
  (void)argc;
  (void)argv;

  char ip_str[16];
  char mask_str[16];
  char gw_str[16];
  ip4addr_ntoa_r(netif_ip4_addr(&gnetif), ip_str, sizeof(ip_str));
  ip4addr_ntoa_r(netif_ip4_netmask(&gnetif), mask_str, sizeof(mask_str));
  ip4addr_ntoa_r(netif_ip4_gw(&gnetif), gw_str, sizeof(gw_str));

  bool link_up = netif_is_link_up(&gnetif);
  uint32_t maccr = heth.Instance->MACCR;
  const char *speed_str = ((maccr & ETH_MACCR_FES) != 0UL) ? "100M" : "10M";
  const char *duplex_str = ((maccr & ETH_MACCR_DM) != 0UL) ? "Full-Duplex" : "Half-Duplex";

  bsp_uart_printf("========== Ethernet / LwIP Status ==========\r\n");
  bsp_uart_printf("Netif   : %c%c%u | Admin=%s | Link=%s",
                  gnetif.name[0], gnetif.name[1], (unsigned)gnetif.num,
                  netif_is_up(&gnetif) ? "UP" : "DOWN",
                  link_up ? "UP" : "DOWN");
  if (link_up)
  {
    bsp_uart_printf(" (%s %s)", speed_str, duplex_str);
  }
  bsp_uart_printf("\r\n");
  bsp_uart_printf("MAC     : %02X:%02X:%02X:%02X:%02X:%02X\r\n",
                  gnetif.hwaddr[0], gnetif.hwaddr[1], gnetif.hwaddr[2],
                  gnetif.hwaddr[3], gnetif.hwaddr[4], gnetif.hwaddr[5]);
  bsp_uart_printf("IPv4    : %s\r\n", ip_str);
  bsp_uart_printf("Netmask : %s\r\n", mask_str);
  bsp_uart_printf("Gateway : %s\r\n", gw_str);

  app_modbus_tcp_stats_t mb;
  app_modbus_tcp_get_stats(&mb);
  bsp_uart_printf("MB-TCP  : port=%u | state=%s | client=%s (total_conns=%lu)\r\n",
                  (unsigned)APP_MODBUS_TCP_PORT,
                  mb.listening ? "LISTENING" : "INIT",
                  mb.client_connected ? mb.client_ip : "none",
                  (unsigned long)mb.total_conns);
  bsp_uart_printf("MB-Stats: rx=%lu tx=%lu ex=%lu err=%lu\r\n",
                  (unsigned long)mb.rx_frames,
                  (unsigned long)mb.tx_frames,
                  (unsigned long)mb.ex_frames,
                  (unsigned long)mb.err_frames);
  bsp_uart_printf("============================================\r\n");
  return 0;
}

static int cmd_ota(int argc, char *argv[])
{
  if (argc == 1 || (argc == 2 && strcmp(argv[1], "info") == 0))
  {
    app_rtos_ota_print_info();
    return 0;
  }

  if (argc == 2 && strcmp(argv[1], "rescue") == 0)
  {
    app_rtos_ota_enter_rescue();
    return 0;
  }

  if ((argc == 3 || argc == 4) && strcmp(argv[1], "switch") == 0)
  {
    uint32_t slot;
    if (strcmp(argv[2], "a") == 0 || strcmp(argv[2], "A") == 0)
    {
      slot = BOOT_SLOT_A;
    }
    else if (strcmp(argv[2], "b") == 0 || strcmp(argv[2], "B") == 0)
    {
      slot = BOOT_SLOT_B;
    }
    else
    {
      bsp_uart_printf("Usage: ota switch <a|b> [pending]\r\n");
      return -1;
    }

    bool pending = (argc == 4 && strcmp(argv[3], "pending") == 0);
    if (!app_rtos_ota_switch_slot(slot, pending))
    {
      bsp_uart_printf("BootMeta save FAILED!\r\n");
      return -1;
    }

    bsp_uart_printf(
        "[OTA] Switched active -> Slot %c (%s). Rebooting...\r\n",
        (slot == BOOT_SLOT_B) ? 'B' : 'A',
        pending ? "PENDING_VERIFY" : "CONFIRMED");
    HAL_Delay(30U);
    NVIC_SystemReset();
    return 0;
  }

  if (argc == 3 && strcmp(argv[1], "devcrc") == 0)
  {
    uint32_t slot;
    if (strcmp(argv[2], "a") == 0 || strcmp(argv[2], "A") == 0)
    {
      slot = BOOT_SLOT_A;
    }
    else if (strcmp(argv[2], "b") == 0 || strcmp(argv[2], "B") == 0)
    {
      slot = BOOT_SLOT_B;
    }
    else
    {
      bsp_uart_printf("Usage: ota devcrc <a|b>\r\n");
      return -1;
    }

    if (!app_rtos_ota_set_devcrc(slot))
    {
      bsp_uart_printf("BootMeta save FAILED!\r\n");
      return -1;
    }
    bsp_uart_printf(
        "[OTA] Slot %c CRC set to DEV_BYPASS (0xFFFFFFFF) for ST-Link debug.\r\n",
        (slot == BOOT_SLOT_B) ? 'B' : 'A');
    return 0;
  }

  bsp_uart_printf("Usage: ota [info|rescue|switch <a|b> [pending]|devcrc <a|b>]\r\n");
  return -1;
}

static int cmd_can(int argc, char *argv[])
{
  if (argc == 1 || (argc == 2 && strcmp(argv[1], "status") == 0))
  {
    app_rtos_can_print_status();
    return 0;
  }

  if (argc >= 2 && strcmp(argv[1], "tx") == 0)
  {
    uint32_t id = 0x18FU;
    if (argc >= 3)
    {
      id = (uint32_t)strtoul(argv[2], NULL, 0);
      if (id > 0x7FFUL)
      {
        bsp_uart_printf("Invalid StdId (must be 0x000~0x7FF)\r\n");
        return -1;
      }
    }
    static uint8_t s_seq = 0U;
    uint8_t payload[8] = {0xDE, 0xAD, 0xBE, 0xEF, 0xF4, 0x07, 0x00, s_seq++};
    bool ok = bsp_can_send_std(id, payload, 8U);
    bsp_uart_printf("[CAN-TX] ID=0x%03lX DLC=8 -> %s\r\n",
                    (unsigned long)id,
                    ok ? "QUEUED" : "FAIL (Bus-Off or TX full)");
    return ok ? 0 : -1;
  }

  if (argc == 3 && strcmp(argv[1], "stream") == 0)
  {
    if (strcmp(argv[2], "on") == 0)
    {
      app_rtos_can_set_stream(true);
      bsp_uart_printf("[CAN] 20 ms telemetry stream: ON\r\n");
      return 0;
    }
    if (strcmp(argv[2], "off") == 0)
    {
      app_rtos_can_set_stream(false);
      bsp_uart_printf("[CAN] 20 ms telemetry stream: OFF\r\n");
      return 0;
    }
  }

  if (argc == 3 && strcmp(argv[1], "filter") == 0)
  {
    if (strcmp(argv[2], "strict") == 0)
    {
      (void)bsp_can_set_filter_strict(true);
      bsp_uart_printf("[CAN] Hardware filter: STRICT (0x200~0x20F, mask=0x7F0)\r\n");
      return 0;
    }
    if (strcmp(argv[2], "all") == 0)
    {
      (void)bsp_can_set_filter_strict(false);
      bsp_uart_printf("[CAN] Hardware filter: ACCEPT-ALL\r\n");
      return 0;
    }
  }

  bsp_uart_printf("Usage: can [status | tx [hex_id] | stream <on|off> | filter <strict|all>]\r\n");
  return -1;
}

static int cmd_rs485(int argc, char *argv[])
{
  if (argc == 1 || (argc == 2 && strcmp(argv[1], "status") == 0))
  {
    bsp_rs485_stats_t hw;
    app_modbus_rtu_stats_t rtu;
    bsp_rs485_get_stats(&hw);
    app_modbus_rtu_get_stats(&rtu);

    bsp_uart_printf("=============== RS485 / Modbus RTU ===============\r\n");
    bsp_uart_printf("UART/DE : USART3 (PB10/PB11, 115200 8N1) | DE=PG8 (TC-gated)\r\n");
    bsp_uart_printf("Framing : TIM4 3.5T = 1750 us | Slave Addr = 0x%02X | Init=%s\r\n",
                    (unsigned)rtu.slave_addr,
                    hw.initialized ? "OK" : "FAIL");
    bsp_uart_printf("RS485 HW: rx_frm=%lu tx_frm=%lu | rx_B=%lu tx_B=%lu\r\n",
                    (unsigned long)hw.rx_frames,
                    (unsigned long)hw.tx_frames,
                    (unsigned long)hw.rx_bytes,
                    (unsigned long)hw.tx_bytes);
    bsp_uart_printf("HW Err  : hw_err=%lu ovf=%lu busy_drop=%lu\r\n",
                    (unsigned long)hw.rx_hw_err,
                    (unsigned long)hw.rx_ovf_err,
                    (unsigned long)hw.rx_busy_drop);
    bsp_uart_printf("MB-RTU  : valid=%lu rsp=%lu ex=%lu | crc_err=%lu short=%lu other=%lu\r\n",
                    (unsigned long)rtu.rx_valid_frames,
                    (unsigned long)rtu.tx_rsp_frames,
                    (unsigned long)rtu.ex_frames,
                    (unsigned long)rtu.err_crc,
                    (unsigned long)rtu.err_short,
                    (unsigned long)rtu.other_addr);
    bsp_uart_printf("==================================================\r\n");
    return 0;
  }

  if (argc == 2 && strcmp(argv[1], "tx") == 0)
  {
    static const uint8_t msg[] = "F407-RS485-OK\r\n";
    bool ok = bsp_rs485_send(msg, sizeof(msg) - 1U);
    bsp_uart_printf("[RS485] Raw TX (%u B) -> %s\r\n",
                    (unsigned)(sizeof(msg) - 1U),
                    ok ? "OK" : "BUSY");
    return ok ? 0 : -1;
  }

  bsp_uart_printf("Usage: rs485 [status | tx]\r\n");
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
    {"info", "Show clocks, reset cause, FSM, uptime & UART stats", cmd_info},
    {"ps", "Show FreeRTOS tasks, stack/heap watermark & 20ms jitter", cmd_ps},
    {"led", "Control LED: led <0|1> <on|off|toggle>", cmd_led},
    {"i2c", "I2C1 tools: i2c <scan|recover>", cmd_i2c},
    {"eeprom", "24C02 tools: eeprom test | read <addr> <len>", cmd_eeprom},
    {"flash",
     "SPI Flash tools: flash id | test | read <addr> <len>",
     cmd_flash},
    {"adc", "ADC1 tools: adc | adc alpha <0.001~1.0>", cmd_adc},
    {"calib", "2-pt calib: calib show | reset <ch> | <ch> <x1> <mv1> <x2> <mv2>", cmd_calib},
    {"fault",
     "FSM & WDG: fault [status|transient|permanent|clear|deadlock <task>|hardfault]",
     cmd_fault},
    {"crash", "HardFault black box: crash [dump|clear]", cmd_crash},
    {"net", "Show Ethernet link, MAC and IPv4 status", cmd_net},
    {"can", "CAN1 tools: can [status|tx [id]|stream <on|off>|filter <strict|all>]", cmd_can},
    {"rs485", "RS485 & Modbus RTU tools: rs485 [status|tx]", cmd_rs485},
    {"ota", "A/B OTA tools: ota [info|rescue|switch <a|b> [pending]|devcrc <a|b>]", cmd_ota},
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
