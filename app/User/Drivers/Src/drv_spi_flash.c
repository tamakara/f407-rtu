#include "drv_spi_flash.h"
#include "bsp_spi.h"
#include <stddef.h>

/* 标准 JEDEC SPI NOR Flash 指令集（兼容 W25Q128 / GD25Q128 / RC25Q128 等） */
#define CMD_WRITE_ENABLE 0x06U
#define CMD_READ_SR1 0x05U
#define CMD_READ_DATA 0x03U
#define CMD_PAGE_PROGRAM 0x02U
#define CMD_SECTOR_ERASE_4K 0x20U
#define CMD_READ_JEDEC_ID 0x9FU

#define SR1_BUSY_MASK 0x01U
#define FLASH_PAGE_PROG_TIMEOUT_MS 50U
#define FLASH_SECTOR_ERASE_TIMEOUT_MS 1000U

static bool flash_write_enable(void)
{
  uint8_t cmd = CMD_WRITE_ENABLE;
  bsp_spi_flash_cs(true);
  bool ok = bsp_spi_tx(&cmd, 1U);
  bsp_spi_flash_cs(false);
  return ok;
}

static bool flash_wait_busy(uint32_t timeout_ms)
{
  uint8_t cmd = CMD_READ_SR1;
  uint8_t sr1 = 0U;
  uint32_t start = bsp_spi_get_tick_ms();

  while (true)
  {
    bsp_spi_flash_cs(true);
    bool ok = bsp_spi_tx(&cmd, 1U) && bsp_spi_rx(&sr1, 1U);
    bsp_spi_flash_cs(false);

    if (!ok)
    {
      return false;
    }
    if ((sr1 & SR1_BUSY_MASK) == 0U)
    {
      return true;
    }
    if ((bsp_spi_get_tick_ms() - start) > timeout_ms)
    {
      return false;
    }
  }
}

bool drv_spi_flash_init(void)
{
  bsp_spi_init();

  uint8_t id[3] = {0U, 0U, 0U};
  if (!drv_spi_flash_read_jedec_id(id))
  {
    return false;
  }

  /* 全 0x00 或全 0xFF 通常表示线路断路、片选未拉低或芯片无响应 */
  if ((id[0] == 0x00U && id[1] == 0x00U && id[2] == 0x00U) ||
      (id[0] == 0xFFU && id[1] == 0xFFU && id[2] == 0xFFU))
  {
    return false;
  }

  return true;
}

bool drv_spi_flash_read_jedec_id(uint8_t id[3])
{
  if (id == NULL)
  {
    return false;
  }

  uint8_t cmd = CMD_READ_JEDEC_ID;
  bsp_spi_flash_cs(true);
  bool ok = bsp_spi_tx(&cmd, 1U) && bsp_spi_rx(id, 3U);
  bsp_spi_flash_cs(false);
  return ok;
}

bool drv_spi_flash_erase_sector_4k(uint32_t addr)
{
  if (!flash_write_enable())
  {
    return false;
  }

  /* 24 位大端地址 */
  uint8_t frame[4];
  frame[0] = CMD_SECTOR_ERASE_4K;
  frame[1] = (uint8_t)((addr >> 16U) & 0xFFU);
  frame[2] = (uint8_t)((addr >> 8U) & 0xFFU);
  frame[3] = (uint8_t)(addr & 0xFFU);

  bsp_spi_flash_cs(true);
  bool ok = bsp_spi_tx(frame, sizeof(frame));
  bsp_spi_flash_cs(false);
  if (!ok)
  {
    return false;
  }

  return flash_wait_busy(FLASH_SECTOR_ERASE_TIMEOUT_MS);
}

bool drv_spi_flash_write(uint32_t addr, const uint8_t *data, uint32_t len)
{
  if (data == NULL || len == 0U)
  {
    return false;
  }

  uint32_t cur_addr = addr;
  uint32_t remain = len;
  const uint8_t *ptr = data;

  while (remain > 0U)
  {
    /* 按 256 字节页边界自动拆包，防止页内地址卷回覆盖本页开头 */
    uint32_t page_rem = SPI_FLASH_PAGE_SIZE - (cur_addr % SPI_FLASH_PAGE_SIZE);
    uint32_t chunk = (remain < page_rem) ? remain : page_rem;

    /* 每次页编程前必须先发写使能 0x06（编程结束后芯片会自动清零 WEL） */
    if (!flash_write_enable())
    {
      return false;
    }

    uint8_t header[4];
    header[0] = CMD_PAGE_PROGRAM;
    header[1] = (uint8_t)((cur_addr >> 16U) & 0xFFU);
    header[2] = (uint8_t)((cur_addr >> 8U) & 0xFFU);
    header[3] = (uint8_t)(cur_addr & 0xFFU);

    bsp_spi_flash_cs(true);
    bool ok = bsp_spi_tx(header, sizeof(header)) && bsp_spi_tx(ptr, (uint16_t)chunk);
    bsp_spi_flash_cs(false);
    if (!ok)
    {
      return false;
    }

    if (!flash_wait_busy(FLASH_PAGE_PROG_TIMEOUT_MS))
    {
      return false;
    }

    cur_addr += chunk;
    ptr += chunk;
    remain -= chunk;
  }

  return true;
}

bool drv_spi_flash_read(uint32_t addr, uint8_t *out, uint32_t len)
{
  if (out == NULL || len == 0U)
  {
    return false;
  }

  uint8_t header[4];
  header[0] = CMD_READ_DATA;
  header[1] = (uint8_t)((addr >> 16U) & 0xFFU);
  header[2] = (uint8_t)((addr >> 8U) & 0xFFU);
  header[3] = (uint8_t)(addr & 0xFFU);

  bsp_spi_flash_cs(true);
  bool ok = bsp_spi_tx(header, sizeof(header));

  uint32_t remain = len;
  uint8_t *ptr = out;
  while (ok && remain > 0U)
  {
    uint16_t chunk = (remain > 4096U) ? 4096U : (uint16_t)remain;
    ok = bsp_spi_rx(ptr, chunk);
    ptr += chunk;
    remain -= chunk;
  }

  bsp_spi_flash_cs(false);
  return ok;
}
