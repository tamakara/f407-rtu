#ifndef APP_MODBUS_RTU_H
#define APP_MODBUS_RTU_H

#include "FreeRTOS.h"
#include "task.h"
#include <stdint.h>

#define APP_MODBUS_RTU_SLAVE_ADDR 1U   /* 默认从站地址 0x01 */
#define APP_MODBUS_RTU_PRIO       18U  /* 高于 TCP/CLI(16)，低于采集/安全/通信(32/28/24) */
#define APP_MODBUS_RTU_STACK_W    384U /* 1536 B */

typedef struct
{
  uint8_t slave_addr;
  uint32_t rx_valid_frames;
  uint32_t tx_rsp_frames;
  uint32_t ex_frames;
  uint32_t err_crc;
  uint32_t err_short;
  uint32_t other_addr;
} app_modbus_rtu_stats_t;

TaskHandle_t app_modbus_rtu_start(void);
void app_modbus_rtu_get_stats(app_modbus_rtu_stats_t *out);

#endif /* APP_MODBUS_RTU_H */
