#ifndef BSP_SPI_H
#define BSP_SPI_H

#include <stdbool.h>
#include <stdint.h>

void bsp_spi_init(void);
void bsp_spi_flash_cs(bool active);
bool bsp_spi_tx(const uint8_t *tx, uint16_t len);
bool bsp_spi_rx(uint8_t *rx, uint16_t len);
uint32_t bsp_spi_get_tick_ms(void);

#endif /* BSP_SPI_H */
