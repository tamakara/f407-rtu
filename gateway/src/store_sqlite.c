#include "store_sqlite.h"

#include <pthread.h>
#include <sqlite3.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define STORE_MAX_ROWS 100000LL

struct store_sqlite
{
    sqlite3 *db;
    pthread_mutex_t mu;
};

static bool exec_sql(sqlite3 *db, const char *sql)
{
    char *errmsg = NULL;
    int rc = sqlite3_exec(db, sql, NULL, NULL, &errmsg);
    if (rc != SQLITE_OK)
    {
        fprintf(stderr, "[SQLITE] SQL error: %s\n", errmsg ? errmsg : sqlite3_errmsg(db));
        sqlite3_free(errmsg);
        return false;
    }
    return true;
}

store_sqlite_t *store_sqlite_open(const char *db_path)
{
    store_sqlite_t *st = calloc(1U, sizeof(*st));
    if (st == NULL)
    {
        return NULL;
    }
    pthread_mutex_init(&st->mu, NULL);

    if (sqlite3_open(db_path, &st->db) != SQLITE_OK)
    {
        fprintf(stderr, "[SQLITE] Failed to open %s: %s\n",
                db_path, st->db ? sqlite3_errmsg(st->db) : "OOM");
        if (st->db != NULL)
        {
            sqlite3_close(st->db);
        }
        pthread_mutex_destroy(&st->mu);
        free(st);
        return NULL;
    }

    /* WAL 日志模式: 读写高并发、崩溃/kill -9 后事务原子恢复不损坏库 */
    if (!exec_sql(st->db, "PRAGMA journal_mode=WAL;") ||
        !exec_sql(st->db, "PRAGMA synchronous=NORMAL;") ||
        !exec_sql(st->db, "PRAGMA busy_timeout=3000;") ||
        !exec_sql(st->db,
                  "CREATE TABLE IF NOT EXISTS outbox ("
                  "  id      INTEGER PRIMARY KEY AUTOINCREMENT,"
                  "  ts_ms   INTEGER NOT NULL,"
                  "  payload TEXT    NOT NULL"
                  ");"))
    {
        store_sqlite_close(st);
        return NULL;
    }

    return st;
}

void store_sqlite_close(store_sqlite_t *st)
{
    if (st == NULL)
    {
        return;
    }
    pthread_mutex_lock(&st->mu);
    if (st->db != NULL)
    {
        sqlite3_close(st->db);
        st->db = NULL;
    }
    pthread_mutex_unlock(&st->mu);
    pthread_mutex_destroy(&st->mu);
    free(st);
}

bool store_sqlite_push(store_sqlite_t *st, int64_t ts_ms, const char *payload, int64_t *out_id)
{
    sqlite3_stmt *stmt = NULL;
    bool ok = false;

    if ((st == NULL) || (payload == NULL))
    {
        return false;
    }

    pthread_mutex_lock(&st->mu);

    const char *sql = "INSERT INTO outbox (ts_ms, payload) VALUES (?1, ?2);";
    if (sqlite3_prepare_v2(st->db, sql, -1, &stmt, NULL) == SQLITE_OK)
    {
        sqlite3_bind_int64(stmt, 1, ts_ms);
        sqlite3_bind_text(stmt, 2, payload, -1, SQLITE_TRANSIENT);
        if (sqlite3_step(stmt) == SQLITE_DONE)
        {
            ok = true;
            if (out_id != NULL)
            {
                *out_id = sqlite3_last_insert_rowid(st->db);
            }
        }
        sqlite3_finalize(stmt);
    }

    /* 防长期断网撑爆磁盘: 超过上限自动淘汰最旧记录 */
    if (ok)
    {
        (void)exec_sql(
            st->db,
            "DELETE FROM outbox WHERE id IN ("
            "  SELECT id FROM outbox ORDER BY id DESC LIMIT -1 OFFSET 100000"
            ");");
    }

    pthread_mutex_unlock(&st->mu);
    return ok;
}

size_t store_sqlite_peek_oldest(store_sqlite_t *st, store_record_t *out_arr, size_t max_count)
{
    sqlite3_stmt *stmt = NULL;
    size_t count = 0U;

    if ((st == NULL) || (out_arr == NULL) || (max_count == 0U))
    {
        return 0U;
    }

    pthread_mutex_lock(&st->mu);

    const char *sql = "SELECT id, ts_ms, payload FROM outbox ORDER BY id ASC LIMIT ?1;";
    if (sqlite3_prepare_v2(st->db, sql, -1, &stmt, NULL) == SQLITE_OK)
    {
        sqlite3_bind_int64(stmt, 1, (sqlite3_int64)max_count);
        while ((count < max_count) && (sqlite3_step(stmt) == SQLITE_ROW))
        {
            out_arr[count].id = sqlite3_column_int64(stmt, 0);
            out_arr[count].ts_ms = sqlite3_column_int64(stmt, 1);
            const unsigned char *txt = sqlite3_column_text(stmt, 2);
            snprintf(out_arr[count].payload, sizeof(out_arr[count].payload),
                     "%s", (txt != NULL) ? (const char *)txt : "");
            count++;
        }
        sqlite3_finalize(stmt);
    }

    pthread_mutex_unlock(&st->mu);
    return count;
}

bool store_sqlite_delete(store_sqlite_t *st, int64_t id)
{
    sqlite3_stmt *stmt = NULL;
    bool ok = false;

    if (st == NULL)
    {
        return false;
    }

    pthread_mutex_lock(&st->mu);

    const char *sql = "DELETE FROM outbox WHERE id = ?1;";
    if (sqlite3_prepare_v2(st->db, sql, -1, &stmt, NULL) == SQLITE_OK)
    {
        sqlite3_bind_int64(stmt, 1, id);
        ok = (sqlite3_step(stmt) == SQLITE_DONE);
        sqlite3_finalize(stmt);
    }

    pthread_mutex_unlock(&st->mu);
    return ok;
}

int64_t store_sqlite_count(store_sqlite_t *st)
{
    sqlite3_stmt *stmt = NULL;
    int64_t total = -1;

    if (st == NULL)
    {
        return -1;
    }

    pthread_mutex_lock(&st->mu);

    const char *sql = "SELECT COUNT(*) FROM outbox;";
    if (sqlite3_prepare_v2(st->db, sql, -1, &stmt, NULL) == SQLITE_OK)
    {
        if (sqlite3_step(stmt) == SQLITE_ROW)
        {
            total = sqlite3_column_int64(stmt, 0);
        }
        sqlite3_finalize(stmt);
    }

    pthread_mutex_unlock(&st->mu);
    return total;
}
