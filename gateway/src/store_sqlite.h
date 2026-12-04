#ifndef STORE_SQLITE_H
#define STORE_SQLITE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define STORE_MAX_PAYLOAD_LEN 512U

typedef struct
{
    int64_t id;
    int64_t ts_ms;
    char payload[STORE_MAX_PAYLOAD_LEN];
} store_record_t;

typedef struct store_sqlite store_sqlite_t;

store_sqlite_t *store_sqlite_open(const char *db_path);
void store_sqlite_close(store_sqlite_t *st);

/* 写入一条遥测记录到本地 WAL Outbox 队列 (断网/强杀进程不丢失) */
bool store_sqlite_push(store_sqlite_t *st, int64_t ts_ms, const char *payload, int64_t *out_id);

/* 按 id 升序取出最早的一批待发记录 (不删除, 待 MQTT QoS1 PUBACK 后再删) */
size_t store_sqlite_peek_oldest(store_sqlite_t *st, store_record_t *out_arr, size_t max_count);

/* MQTT QoS1 发送确认后按 id 精确删除 */
bool store_sqlite_delete(store_sqlite_t *st, int64_t id);

/* 查询当前积压未发记录条数 */
int64_t store_sqlite_count(store_sqlite_t *st);

#endif /* STORE_SQLITE_H */
