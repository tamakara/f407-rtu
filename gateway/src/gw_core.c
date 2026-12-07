#include "gw_core.h"
#include "mb_tcp_client.h"
#include "mqtt_bridge.h"
#include "store_sqlite.h"

#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define GW_CMD_QUEUE_CAP 16U

typedef struct
{
    uint16_t reg_addr;
    uint16_t reg_val;
    char desc[48];
} gw_downlink_cmd_t;

typedef struct
{
    gw_config_t cfg;
    mb_tcp_client_t mb;
    store_sqlite_t *store;
    mqtt_bridge_t *mqtt;

    /* 通知上传线程的新数据条件变量 */
    pthread_mutex_t up_mu;
    pthread_cond_t up_cond;

    /* 下行控制命令队列 (由 MQTT 回调线程入队, 采集线程独占 Modbus Socket 执行) */
    pthread_mutex_t cmd_mu;
    gw_downlink_cmd_t cmd_q[GW_CMD_QUEUE_CAP];
    size_t cmd_head;
    size_t cmd_tail;
    size_t cmd_count;
} gw_ctx_t;

static volatile sig_atomic_t g_stop_flag = 0;

void gw_core_request_stop(void)
{
    g_stop_flag = 1;
}

static int64_t now_epoch_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return ((int64_t)ts.tv_sec * 1000LL) + ((int64_t)ts.tv_nsec / 1000000LL);
}

static int16_t to_s16(uint16_t v)
{
    return (int16_t)v;
}

static const char *fsm_name(uint16_t st)
{
    switch (st)
    {
    case 0U: return "INIT";
    case 1U: return "RUN";
    case 2U: return "FAULT";
    case 3U: return "RECOVER";
    default: return "UNK";
    }
}

/* ==================== 解析下行 JSON 控制指令 (零第三方 JSON 库依赖) ==================== */
static bool parse_int_field(const char *json, const char *key, int *out_val)
{
    const char *p = strstr(json, key);
    if (p == NULL)
    {
        return false;
    }
    p += strlen(key);
    while ((*p == ' ') || (*p == '\t') || (*p == ':') || (*p == '"'))
    {
        p++;
    }
    char *endp = NULL;
    long v = strtol(p, &endp, 10);
    if (endp == p)
    {
        return false;
    }
    *out_val = (int)v;
    return true;
}

static void on_mqtt_downlink(const char *payload, void *user_ctx)
{
    gw_ctx_t *gw = (gw_ctx_t *)user_ctx;
    gw_downlink_cmd_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    bool matched = false;
    int val = 0;

    if (strstr(payload, "inject_transient") != NULL)
    {
        cmd.reg_addr = 1U;
        cmd.reg_val = 1U;
        snprintf(cmd.desc, sizeof(cmd.desc), "inject_transient");
        matched = true;
    }
    else if (strstr(payload, "inject_permanent") != NULL)
    {
        cmd.reg_addr = 1U;
        cmd.reg_val = 2U;
        snprintf(cmd.desc, sizeof(cmd.desc), "inject_permanent");
        matched = true;
    }
    else if (strstr(payload, "clear_fault") != NULL)
    {
        cmd.reg_addr = 1U;
        cmd.reg_val = 3U;
        snprintf(cmd.desc, sizeof(cmd.desc), "clear_fault");
        matched = true;
    }
    else if (parse_int_field(payload, "\"alpha_x1000\"", &val) && (val >= 1) && (val <= 1000))
    {
        cmd.reg_addr = 0U;
        cmd.reg_val = (uint16_t)val;
        snprintf(cmd.desc, sizeof(cmd.desc), "alpha_x1000=%d", val);
        matched = true;
    }
    else if (parse_int_field(payload, "\"alarm_thresh_mv\"", &val) && (val >= 0) && (val <= 3300))
    {
        cmd.reg_addr = 2U;
        cmd.reg_val = (uint16_t)val;
        snprintf(cmd.desc, sizeof(cmd.desc), "alarm_thresh_mv=%d", val);
        matched = true;
    }

    if (!matched)
    {
        printf("[GW-CMD] Ignored unrecognized payload: %s\n", payload);
        return;
    }

    pthread_mutex_lock(&gw->cmd_mu);
    if (gw->cmd_count < GW_CMD_QUEUE_CAP)
    {
        gw->cmd_q[gw->cmd_head] = cmd;
        gw->cmd_head = (gw->cmd_head + 1U) % GW_CMD_QUEUE_CAP;
        gw->cmd_count++;
    }
    pthread_mutex_unlock(&gw->cmd_mu);
}

static bool pop_downlink_cmd(gw_ctx_t *gw, gw_downlink_cmd_t *out)
{
    bool has = false;
    pthread_mutex_lock(&gw->cmd_mu);
    if (gw->cmd_count > 0U)
    {
        *out = gw->cmd_q[gw->cmd_tail];
        gw->cmd_tail = (gw->cmd_tail + 1U) % GW_CMD_QUEUE_CAP;
        gw->cmd_count--;
        has = true;
    }
    pthread_mutex_unlock(&gw->cmd_mu);
    return has;
}

static void sleep_interruptible_ms(int total_ms)
{
    int elapsed = 0;
    while (!g_stop_flag && (elapsed < total_ms))
    {
        struct timespec ts = {0, 100L * 1000000L}; /* 100 ms 切片, 保证 Ctrl+C 立即响应 */
        int step = (total_ms - elapsed) < 100 ? (total_ms - elapsed) : 100;
        ts.tv_nsec = (long)step * 1000000L;
        nanosleep(&ts, NULL);
        elapsed += step;
    }
}

/* ==================== 线程 1: Modbus TCP 采集 + 下行遥控执行 ==================== */
static void *poller_thread_fn(void *arg)
{
    gw_ctx_t *gw = (gw_ctx_t *)arg;
    int retry_ms = 1000;

    printf("[POLLER] Started (target=%s:%u, interval=%d ms)\n",
           gw->cfg.rtu_host, (unsigned)gw->cfg.rtu_port, gw->cfg.poll_interval_ms);

    while (!g_stop_flag)
    {
        if (!mb_tcp_is_connected(&gw->mb))
        {
            if (mb_tcp_connect(&gw->mb))
            {
                printf("[POLLER] Connected to STM32 RTU %s:%u\n",
                       gw->cfg.rtu_host, (unsigned)gw->cfg.rtu_port);
                retry_ms = 1000;
            }
            else
            {
                printf("[POLLER] RTU unreachable (%s:%u), retrying in %d ms...\n",
                       gw->cfg.rtu_host, (unsigned)gw->cfg.rtu_port, retry_ms);
                sleep_interruptible_ms(retry_ms);
                if (retry_ms < 5000)
                {
                    retry_ms += 1000;
                }
                continue;
            }
        }

        /* 优先执行来自 MQTT 的下行控制命令 */
        gw_downlink_cmd_t cmd;
        while (!g_stop_flag && pop_downlink_cmd(gw, &cmd))
        {
            bool ok = mb_tcp_write_single_reg(&gw->mb, cmd.reg_addr, cmd.reg_val);
            char ack_json[160];
            snprintf(ack_json, sizeof(ack_json),
                     "{\"ok\":%s,\"action\":\"%s\",\"reg\":%u,\"val\":%u}",
                     ok ? "true" : "false", cmd.desc,
                     (unsigned)cmd.reg_addr, (unsigned)cmd.reg_val);
            printf("[POLLER] Exec cmd '%s' (HR[%u]=%u) -> %s\n",
                   cmd.desc, (unsigned)cmd.reg_addr, (unsigned)cmd.reg_val,
                   ok ? "OK" : "FAIL");
            (void)mqtt_bridge_publish_qos1(gw->mqtt, mqtt_bridge_topic_cmd_ack(gw->mqtt), ack_json, false);
            if (!ok)
            {
                break;
            }
        }

        /* 读取 18 路输入寄存器 (与 STM32 modbus_reg.h 严格对齐) */
        uint16_t ir[18];
        if (!mb_tcp_read_input_regs(&gw->mb, 0U, 18U, ir))
        {
            printf("[POLLER] Modbus read failed -> reconnecting...\n");
            mb_tcp_disconnect(&gw->mb);
            sleep_interruptible_ms(1000);
            continue;
        }

        int64_t ts_ms = now_epoch_ms();
        const char *slot_str = ((ir[14] & (1U << 8U)) != 0U) ? "B" : "A";
        char json[STORE_MAX_PAYLOAD_LEN];
        snprintf(
            json, sizeof(json),
            "{\"ts_ms\":%lld,\"ch_mv\":[%d,%d,%d,%d],\"raw\":[%u,%u,%u,%u],"
            "\"fsm\":\"%s\",\"fault_mask\":%u,\"slot\":\"%s\","
            "\"uptime_s\":%u,\"acq_seq\":%u,\"max_jitter_us\":%u}",
            (long long)ts_ms,
            (int)to_s16(ir[0]), (int)to_s16(ir[1]), (int)to_s16(ir[2]), (int)to_s16(ir[3]),
            (unsigned)ir[4], (unsigned)ir[5], (unsigned)ir[6], (unsigned)ir[7],
            fsm_name(ir[12]), (unsigned)ir[13], slot_str,
            (unsigned)ir[15], (unsigned)ir[16], (unsigned)ir[17]);

        /* 先落盘 SQLite3 WAL 队列, 再唤醒上传线程 (真零丢数 Outbox 架构) */
        int64_t row_id = 0;
        if (store_sqlite_push(gw->store, ts_ms, json, &row_id))
        {
            pthread_mutex_lock(&gw->up_mu);
            pthread_cond_signal(&gw->up_cond);
            pthread_mutex_unlock(&gw->up_mu);

            if (!mqtt_bridge_is_connected(gw->mqtt))
            {
                int64_t pending = store_sqlite_count(gw->store);
                printf("[STORE] MQTT offline -> buffered id=%lld seq=%u ch0=%dmV (pending=%lld)\n",
                       (long long)row_id, (unsigned)ir[16], (int)to_s16(ir[0]), (long long)pending);
            }
        }

        /* 睡眠等待下一采样周期, 期间每 100ms 检查是否有紧急下行命令立刻唤醒执行 */
        int slept = 0;
        while (!g_stop_flag && (slept < gw->cfg.poll_interval_ms))
        {
            pthread_mutex_lock(&gw->cmd_mu);
            size_t has_cmd = gw->cmd_count;
            pthread_mutex_unlock(&gw->cmd_mu);
            if (has_cmd > 0U)
            {
                break;
            }
            sleep_interruptible_ms(100);
            slept += 100;
        }
    }

    mb_tcp_disconnect(&gw->mb);
    printf("[POLLER] Stopped.\n");
    return NULL;
}

/* ==================== 线程 2: MQTT QoS1 上报 + 断网积压按序补传 ==================== */
static void *uploader_thread_fn(void *arg)
{
    gw_ctx_t *gw = (gw_ctx_t *)arg;
    store_record_t batch[20];
    bool was_offline = true;

    printf("[UPLOADER] Started (broker=%s, db=%s)\n", gw->cfg.broker_uri, gw->cfg.db_path);

    while (!g_stop_flag)
    {
        if (!mqtt_bridge_is_connected(gw->mqtt))
        {
            if (mqtt_bridge_connect(gw->mqtt))
            {
                int64_t backlog = store_sqlite_count(gw->store);
                if (was_offline && (backlog > 0))
                {
                    printf("[UPLOADER] Broker back ONLINE! Replaying %lld buffered SQLite records in order...\n",
                           (long long)backlog);
                }
                was_offline = false;
            }
            else
            {
                was_offline = true;
                sleep_interruptible_ms(2000);
                continue;
            }
        }

        /* 严格按 id ASC 取出最老的一批记录, QoS1 收到 PUBACK 后才从 SQLite 删除 */
        size_t n = store_sqlite_peek_oldest(gw->store, batch, 20U);
        if (n > 0U)
        {
            bool send_failed = false;
            for (size_t i = 0U; (i < n) && !g_stop_flag; i++)
            {
                if (mqtt_bridge_publish_qos1(gw->mqtt, mqtt_bridge_topic_telemetry(gw->mqtt), batch[i].payload, false))
                {
                    (void)store_sqlite_delete(gw->store, batch[i].id);
                    int64_t rem = store_sqlite_count(gw->store);
                    printf("[UPLOADER] QoS1 OK id=%lld (pending=%lld) %s\n",
                           (long long)batch[i].id, (long long)rem, batch[i].payload);
                }
                else
                {
                    printf("[UPLOADER] QoS1 publish failed at id=%lld -> kept in SQLite for replay\n",
                           (long long)batch[i].id);
                    was_offline = true;
                    send_failed = true;
                    break;
                }
            }
            if (send_failed)
            {
                sleep_interruptible_ms(1500);
            }
            continue; /* 还有积压时立刻取下一批, 直到清空 */
        }

        /* 队列已空: 等待新数据信号或 500ms 超时醒来检查停止标志 */
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_nsec += 500L * 1000000L;
        if (ts.tv_nsec >= 1000000000L)
        {
            ts.tv_sec += 1;
            ts.tv_nsec -= 1000000000L;
        }
        pthread_mutex_lock(&gw->up_mu);
        if (!g_stop_flag)
        {
            (void)pthread_cond_timedwait(&gw->up_cond, &gw->up_mu, &ts);
        }
        pthread_mutex_unlock(&gw->up_mu);
    }

    printf("[UPLOADER] Stopped.\n");
    return NULL;
}

int gw_core_run(const gw_config_t *cfg)
{
    gw_ctx_t gw;
    memset(&gw, 0, sizeof(gw));
    gw.cfg = *cfg;

    pthread_mutex_init(&gw.up_mu, NULL);
    pthread_cond_init(&gw.up_cond, NULL);
    pthread_mutex_init(&gw.cmd_mu, NULL);

    mb_tcp_init(&gw.mb, cfg->rtu_host, cfg->rtu_port, 1U, 1500);

    gw.store = store_sqlite_open(cfg->db_path);
    if (gw.store == NULL)
    {
        return 1;
    }

    gw.mqtt = mqtt_bridge_create(cfg->broker_uri, cfg->device_id, on_mqtt_downlink, &gw);
    if (gw.mqtt == NULL)
    {
        store_sqlite_close(gw.store);
        return 1;
    }

    printf("============================================================\n");
    printf("[GW] f407-rtu Linux C Edge Gateway v1.0 starting...\n");
    printf("[GW] DevID=%s | ClientID=%s | RTU=%s:%u\n",
           cfg->device_id, mqtt_bridge_client_id(gw.mqtt),
           cfg->rtu_host, (unsigned)cfg->rtu_port);
    printf("[GW] Broker=%s | DB=%s | Pending=%lld\n",
           cfg->broker_uri, cfg->db_path, (long long)store_sqlite_count(gw.store));
    printf("============================================================\n");

    pthread_t th_poller;
    pthread_t th_uploader;

    (void)pthread_create(&th_poller, NULL, poller_thread_fn, &gw);
    (void)pthread_create(&th_uploader, NULL, uploader_thread_fn, &gw);

    while (!g_stop_flag)
    {
        sleep_interruptible_ms(200);
    }

    printf("\n[GW] Shutdown signal received, draining cleanly...\n");
    pthread_mutex_lock(&gw.up_mu);
    pthread_cond_broadcast(&gw.up_cond);
    pthread_mutex_unlock(&gw.up_mu);

    pthread_join(th_poller, NULL);
    pthread_join(th_uploader, NULL);

    mqtt_bridge_destroy(gw.mqtt);
    store_sqlite_close(gw.store);

    pthread_mutex_destroy(&gw.cmd_mu);
    pthread_cond_destroy(&gw.up_cond);
    pthread_mutex_destroy(&gw.up_mu);

    printf("[GW] Exited cleanly.\n");
    return 0;
}
