#ifndef DRV_AT24C02_H
#define DRV_AT24C02_H

#include <stdbool.h>
#include <stdint.h>

#define AT24C02_I2C_ADDR_7BIT 0x50U
#define AT24C02_TOTAL_SIZE 256U
#define AT24C02_PAGE_SIZE 8U

bool drv_at24c02_is_ready(void);
bool drv_at24c02_read(uint8_t mem_addr, uint8_t *out, uint16_t len);
bool drv_at24c02_write(uint8_t mem_addr, const uint8_t *data, uint16_t len);

#endif /* DRV_AT24C02_H */
