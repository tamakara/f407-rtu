#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>

typedef void (*bsp_uart_hook_fn_t)(void);

void bsp_uart_init(void);
void bsp_uart_set_tx_lock_hooks(bsp_uart_hook_fn_t lock_fn, bsp_uart_hook_fn_t unlock_fn);
void bsp_uart_set_rx_notify_cb(bsp_uart_hook_fn_t cb);
uint32_t bsp_uart_write(const uint8_t *data, uint32_t len);
uint32_t bsp_uart_read(uint8_t *out, uint32_t len);
uint32_t bsp_uart_rx_available(void);
int bsp_uart_printf(const char *fmt, ...);
uint32_t bsp_uart_get_rx_drop_count(void);
uint32_t bsp_uart_get_tx_drop_count(void);

#endif /* BSP_UART_H */
