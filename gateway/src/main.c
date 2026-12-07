#include "gw_core.h"

#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void handle_stop_signal(int sig)
{
    (void)sig;
    gw_core_request_stop();
}

static void print_usage(const char *prog)
{
    printf("Usage: %s [options]\n"
           "  --device-id <id>       Device ID suffix (default: 0)\n"
           "  --rtu-host <ip>        STM32 Modbus TCP IP (default: 192.168.10.2)\n"
           "  --rtu-port <port>      STM32 Modbus TCP port (default: 502)\n"
           "  --broker <uri>         MQTT broker URI (default: tcp://127.0.0.1:1883)\n"
           "  --db <path>            SQLite3 WAL file path (default: /tmp/f407_gateway_<id>.db)\n"
           "  --interval-ms <ms>     Poll interval in ms (default: 1000)\n",
           prog);
}

int main(int argc, char *argv[])
{
    char default_db[128];
    gw_config_t cfg = {
        .device_id = "0",
        .rtu_host = "192.168.10.2",
        .rtu_port = 502U,
        .broker_uri = "tcp://127.0.0.1:1883",
        .db_path = NULL,
        .poll_interval_ms = 1000,
    };

    /* 行缓冲输出, 确保 systemd journalctl 实时看到每一行日志 */
    setvbuf(stdout, NULL, _IOLBF, 0);
    setvbuf(stderr, NULL, _IOLBF, 0);

    for (int i = 1; i < argc; i++)
    {
        if ((strcmp(argv[i], "--device-id") == 0) && (i + 1 < argc))
        {
            cfg.device_id = argv[++i];
        }
        else if ((strcmp(argv[i], "--rtu-host") == 0) && (i + 1 < argc))
        {
            cfg.rtu_host = argv[++i];
        }
        else if ((strcmp(argv[i], "--rtu-port") == 0) && (i + 1 < argc))
        {
            cfg.rtu_port = (uint16_t)atoi(argv[++i]);
        }
        else if ((strcmp(argv[i], "--broker") == 0) && (i + 1 < argc))
        {
            cfg.broker_uri = argv[++i];
        }
        else if ((strcmp(argv[i], "--db") == 0) && (i + 1 < argc))
        {
            cfg.db_path = argv[++i];
        }
        else if ((strcmp(argv[i], "--interval-ms") == 0) && (i + 1 < argc))
        {
            cfg.poll_interval_ms = atoi(argv[++i]);
            if (cfg.poll_interval_ms < 200)
            {
                cfg.poll_interval_ms = 200;
            }
        }
        else if ((strcmp(argv[i], "-h") == 0) || (strcmp(argv[i], "--help") == 0))
        {
            print_usage(argv[0]);
            return 0;
        }
        else
        {
            fprintf(stderr, "Unknown option: %s\n", argv[i]);
            print_usage(argv[0]);
            return 1;
        }
    }

    if (cfg.db_path == NULL)
    {
        snprintf(default_db, sizeof(default_db), "/tmp/f407_gateway_%.32s.db", cfg.device_id);
        cfg.db_path = default_db;
    }

    /* 忽略 SIGPIPE, 防止对端突然 RST 杀掉整个网关进程 */
    signal(SIGPIPE, SIG_IGN);
    signal(SIGINT, handle_stop_signal);
    signal(SIGTERM, handle_stop_signal);

    return gw_core_run(&cfg);
}
