#ifndef APP_MODBUS_TCP_H
#define APP_MODBUS_TCP_H

#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include <stdint.h>

#define APP_MODBUS_TCP_PORT       502U
#define APP_MODBUS_TCP_STACK_W    640U /* 2560 B */
#define APP_MODBUS_TCP_PRIO       16U  /* 与 task_cli(16) 同级时间片轮转, 防网络洪峰饿死低优任务与联合看门狗 */

typedef struct
{
    bool listening;
    bool client_connected;
    char client_ip[16];
    uint32_t total_conns;
    uint32_t rx_frames;
    uint32_t tx_frames;
    uint32_t ex_frames;
    uint32_t err_frames;
} app_modbus_tcp_stats_t;

TaskHandle_t app_modbus_tcp_start(void);
void app_modbus_tcp_get_stats(app_modbus_tcp_stats_t *out);

#endif /* APP_MODBUS_TCP_H */
