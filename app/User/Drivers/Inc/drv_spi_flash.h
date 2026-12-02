#ifndef DRV_SPI_FLASH_H
#define DRV_SPI_FLASH_H

#include <stdbool.h>
#include <stdint.h>

#define SPI_FLASH_PAGE_SIZE 256U
#define SPI_FLASH_SECTOR_SIZE 4096U

bool drv_spi_flash_init(void);
bool drv_spi_flash_read_jedec_id(uint8_t id[3]);
bool drv_spi_flash_erase_sector_4k(uint32_t addr);
bool drv_spi_flash_write(uint32_t addr, const uint8_t *data, uint32_t len);
bool drv_spi_flash_read(uint32_t addr, uint8_t *out, uint32_t len);

#endif /* DRV_SPI_FLASH_H */
