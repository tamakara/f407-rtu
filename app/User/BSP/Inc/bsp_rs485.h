#ifndef BSP_RS485_H
#define BSP_RS485_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Step 6: RS485 半双工驱动 (USART3 PB10/PB11 + PG8 RS485_DE + TIM4 3.5T 切帧)
 * - 接收：逐字节 RXNE 中断重置 TIM4 (1750 us = 1.75 ms)，溢出即判定一帧完整到达
 * - 发送：拉高 PG8(DE) -> TXE 逐字节装填 -> 末字节等 TC(发送完成) 才拉低 PG8 切回接收
 */

#define BSP_RS485_MAX_FRAME_LEN 256U /* Modbus RTU 最大帧长 256 B */

typedef void (*bsp_rs485_rx_cb_t)(void);

typedef struct
{
  bool initialized;
  bool tx_busy;
  uint32_t rx_frames;
  uint32_t tx_frames;
  uint32_t rx_bytes;
  uint32_t tx_bytes;
  uint32_t rx_ovf_err;
  uint32_t rx_hw_err;
  uint32_t rx_busy_drop;
} bsp_rs485_stats_t;

void bsp_rs485_init(void);
void bsp_rs485_set_rx_notify_cb(bsp_rs485_rx_cb_t cb);
bool bsp_rs485_send(const uint8_t *data, size_t len);
bool bsp_rs485_take_frame(uint8_t *out, size_t max_len, size_t *out_len);
void bsp_rs485_get_stats(bsp_rs485_stats_t *out);

/* 供 stm32f4xx_it.c 中 USART3_IRQHandler / TIM4_IRQHandler 直接调用 */
void bsp_rs485_uart_irq_handler(void);
void bsp_rs485_tim_irq_handler(void);

#endif /* BSP_RS485_H */
