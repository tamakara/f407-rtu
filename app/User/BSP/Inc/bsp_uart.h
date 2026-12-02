#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>

void bsp_uart_init(void);
uint32_t bsp_uart_write(const uint8_t *data, uint32_t len);
uint32_t bsp_uart_read(uint8_t *out, uint32_t len);
uint32_t bsp_uart_rx_available(void);
int bsp_uart_printf(const char *fmt, ...);
uint32_t bsp_uart_get_rx_drop_count(void);
uint32_t bsp_uart_get_tx_drop_count(void);

#endif /* BSP_UART_H */
