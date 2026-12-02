#ifndef DRV_I2C_EEPROM_H
#define DRV_I2C_EEPROM_H

#include <stdbool.h>
#include <stdint.h>

#define I2C_EEPROM_ADDR_7BIT 0x50U
#define I2C_EEPROM_TOTAL_SIZE 256U
#define I2C_EEPROM_PAGE_SIZE 8U

bool drv_i2c_eeprom_is_ready(void);
bool drv_i2c_eeprom_read(uint8_t mem_addr, uint8_t *out, uint16_t len);
bool drv_i2c_eeprom_write(uint8_t mem_addr, const uint8_t *data, uint16_t len);

#endif /* DRV_I2C_EEPROM_H */
