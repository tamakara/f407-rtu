#ifndef GW_CORE_H
#define GW_CORE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    const char *device_id;
    const char *rtu_host;
    uint16_t rtu_port;
    const char *broker_uri;
    const char *db_path;
    int poll_interval_ms;
} gw_config_t;

/* 运行网关主循环 (阻塞直至调用 gw_core_request_stop()) */
int gw_core_run(const gw_config_t *cfg);

/* 信号安全停止请求 (供 SIGINT / SIGTERM 调用) */
void gw_core_request_stop(void);

#endif /* GW_CORE_H */
