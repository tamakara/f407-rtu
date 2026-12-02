#include "drv_i2c_eeprom.h"
#include "bsp_i2c.h"
#include <stddef.h>

#define I2C_EEPROM_WRITE_TIMEOUT_MS 15U

bool drv_i2c_eeprom_is_ready(void)
{
  return bsp_i2c_is_ready(I2C_EEPROM_ADDR_7BIT, 2U);
}

bool drv_i2c_eeprom_read(uint8_t mem_addr, uint8_t *out, uint16_t len)
{
  if (out == NULL || len == 0U)
  {
    return false;
  }
  if (((uint32_t)mem_addr + (uint32_t)len) > I2C_EEPROM_TOTAL_SIZE)
  {
    return false;
  }

  /* 24C02N 顺序读支持跨页连续读取 */
  return bsp_i2c_mem_read(I2C_EEPROM_ADDR_7BIT, mem_addr, BSP_I2C_MEMADD_8BIT, out, len);
}

bool drv_i2c_eeprom_write(uint8_t mem_addr, const uint8_t *data, uint16_t len)
{
  if (data == NULL || len == 0U)
  {
    return false;
  }
  if (((uint32_t)mem_addr + (uint32_t)len) > I2C_EEPROM_TOTAL_SIZE)
  {
    return false;
  }

  uint16_t cur_addr = mem_addr;
  uint16_t remain = len;
  const uint8_t *ptr = data;

  while (remain > 0U)
  {
    /* 按 8 字节页边界自动拆包，防止单次写跨页卷回覆盖本页开头 */
    uint16_t page_rem = (uint16_t)(I2C_EEPROM_PAGE_SIZE - (cur_addr % I2C_EEPROM_PAGE_SIZE));
    uint16_t chunk = (remain < page_rem) ? remain : page_rem;

    if (!bsp_i2c_mem_write(I2C_EEPROM_ADDR_7BIT, cur_addr, BSP_I2C_MEMADD_8BIT, ptr, chunk))
    {
      return false;
    }

    /* ACK 轮询等待 EEPROM 内部写周期完成（典型 ~5 ms） */
    if (!bsp_i2c_wait_ready(I2C_EEPROM_ADDR_7BIT, I2C_EEPROM_WRITE_TIMEOUT_MS))
    {
      return false;
    }

    cur_addr += chunk;
    ptr += chunk;
    remain -= chunk;
  }

  return true;
}
