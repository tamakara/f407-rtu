#ifndef BSP_I2C_H
#define BSP_I2C_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
  BSP_I2C_MEMADD_8BIT = 1U,
  BSP_I2C_MEMADD_16BIT = 2U
} bsp_i2c_memadd_size_t;

bool bsp_i2c_is_ready(uint8_t dev_addr_7bit, uint32_t trials);
bool bsp_i2c_wait_ready(uint8_t dev_addr_7bit, uint32_t timeout_ms);
bool bsp_i2c_mem_write(uint8_t dev_addr_7bit,
                       uint16_t mem_addr,
                       bsp_i2c_memadd_size_t mem_addr_size,
                       const uint8_t *data,
                       uint16_t len);
bool bsp_i2c_mem_read(uint8_t dev_addr_7bit,
                      uint16_t mem_addr,
                      bsp_i2c_memadd_size_t mem_addr_size,
                      uint8_t *data,
                      uint16_t len);
void bsp_i2c_bus_recover(void);

#endif /* BSP_I2C_H */
