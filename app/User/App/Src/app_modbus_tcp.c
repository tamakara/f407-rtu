#include "app_modbus_tcp.h"
#include "bsp_uart.h"
#include "lwip/inet.h"
#include "lwip/netif.h"
#include "lwip/sockets.h"
#include "modbus_core.h"

#include <errno.h>
#include <string.h>

#define MBAP_HEADER_LEN        7U
#define MBAP_MAX_ADU_LEN       (MBAP_HEADER_LEN + MB_MAX_PDU_LEN) /* 260 B */
#define TCP_RECV_TIMEOUT_MS    1000

static TaskHandle_t s_task_tcp = NULL;
static app_modbus_tcp_stats_t s_stats;

/* 严格读取恰好 len 字节 (处理 TCP 拆包与粘包); 返回: 1=成功, 0=超时(可继续等), -1=断开/错误 */
static int tcp_recv_exact(int sock, uint8_t *buf, size_t len)
{
    size_t got = 0U;

    while (got < len)
    {
        int n = lwip_recv(sock, &buf[got], len - got, 0);
        if (n > 0)
        {
            got += (size_t)n;
        }
        else if (n == 0)
        {
            return -1; /* 对端正常关闭 FIN */
        }
        else
        {
            if ((errno == EAGAIN) || (errno == EWOULDBLOCK))
            {
                /* 仅在尚未收到新帧第 1 字节时允许空闲超时返回 0; 帧读到一半超时判为断链 */
                if (got == 0U)
                {
                    return 0;
                }
            }
            return -1;
        }
    }

    return 1;
}

static bool tcp_send_all(int sock, const uint8_t *buf, size_t len)
{
    size_t sent = 0U;

    while (sent < len)
    {
        int n = lwip_send(sock, &buf[sent], len - sent, 0);
        if (n <= 0)
        {
            return false;
        }
        sent += (size_t)n;
    }

    return true;
}

static void handle_client_session(int client_sock)
{
    static uint8_t req_buf[MBAP_MAX_ADU_LEN];
    static uint8_t rsp_buf[MBAP_MAX_ADU_LEN];

    /* 禁用 Nagle 算法确保 Modbus 请求-应答 < 1ms 零粘滞延迟; 开 KeepAlive 踢除拔网线死连接 */
    int flag = 1;
    int keep_idle = 10;
    int keep_intvl = 3;
    int keep_cnt = 3;
    struct timeval tv;
    tv.tv_sec = TCP_RECV_TIMEOUT_MS / 1000;
    tv.tv_usec = (TCP_RECV_TIMEOUT_MS % 1000) * 1000;

    (void)lwip_setsockopt(client_sock, IPPROTO_TCP, TCP_NODELAY, &flag, sizeof(flag));
    (void)lwip_setsockopt(client_sock, SOL_SOCKET, SO_KEEPALIVE, &flag, sizeof(flag));
    (void)lwip_setsockopt(client_sock, IPPROTO_TCP, TCP_KEEPIDLE, &keep_idle, sizeof(keep_idle));
    (void)lwip_setsockopt(client_sock, IPPROTO_TCP, TCP_KEEPINTVL, &keep_intvl, sizeof(keep_intvl));
    (void)lwip_setsockopt(client_sock, IPPROTO_TCP, TCP_KEEPCNT, &keep_cnt, sizeof(keep_cnt));
    (void)lwip_setsockopt(client_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    (void)lwip_setsockopt(client_sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    for (;;)
    {
        /* 1) 先严格读取 7 字节 MBAP 头: [TransID:2][ProtoID:2][Len:2][UnitID:1] */
        int r = tcp_recv_exact(client_sock, req_buf, MBAP_HEADER_LEN);
        if (r == 0)
        {
            continue; /* 客户端空闲, 继续等待下一帧 */
        }
        if (r < 0)
        {
            break; /* 断开或异常, 退回 accept 等待重连 */
        }

        uint16_t proto_id = (uint16_t)(((uint16_t)req_buf[2] << 8U) | req_buf[3]);
        uint16_t mbap_len = (uint16_t)(((uint16_t)req_buf[4] << 8U) | req_buf[5]);

        /* 校验协议号 == 0x0000 (Modbus) 且长度合法 (包含 1B UnitID + 至少 1B FC) */
        if ((proto_id != 0x0000U) || (mbap_len < 2U) || ((mbap_len - 1U) > MB_MAX_PDU_LEN))
        {
            s_stats.err_frames++;
            break; /* 非法协议流, 关闭重来防流错位 */
        }

        size_t pdu_len = (size_t)(mbap_len - 1U);

        /* 2) 读取完整 PDU 载荷 */
        r = tcp_recv_exact(client_sock, &req_buf[MBAP_HEADER_LEN], pdu_len);
        if (r <= 0)
        {
            s_stats.err_frames++;
            break;
        }

        s_stats.rx_frames++;

        /* 3) 交给纯 C Modbus 协议核心处理 PDU */
        size_t rsp_pdu_len = modbus_core_handle_pdu(
            &req_buf[MBAP_HEADER_LEN],
            pdu_len,
            &rsp_buf[MBAP_HEADER_LEN],
            MB_MAX_PDU_LEN);

        if (rsp_pdu_len == 0U)
        {
            s_stats.err_frames++;
            continue;
        }

        if ((rsp_buf[MBAP_HEADER_LEN] & 0x80U) != 0U)
        {
            s_stats.ex_frames++;
        }

        /* 4) 回填 7 字节 MBAP 头 (原样透传 TransID / ProtoID / UnitID, 更新新 Length) */
        uint16_t rsp_mbap_len = (uint16_t)(rsp_pdu_len + 1U);
        rsp_buf[0] = req_buf[0];
        rsp_buf[1] = req_buf[1];
        rsp_buf[2] = 0x00U;
        rsp_buf[3] = 0x00U;
        rsp_buf[4] = (uint8_t)(rsp_mbap_len >> 8U);
        rsp_buf[5] = (uint8_t)(rsp_mbap_len & 0xFFU);
        rsp_buf[6] = req_buf[6];

        if (!tcp_send_all(client_sock, rsp_buf, MBAP_HEADER_LEN + rsp_pdu_len))
        {
            s_stats.err_frames++;
            break;
        }

        s_stats.tx_frames++;
    }
}

static void task_tcp_entry(void *arg)
{
    (void)arg;

    /* 等待 defaultTask 完成 MX_LWIP_Init() 并注册默认网卡 */
    while (netif_default == NULL)
    {
        vTaskDelay(pdMS_TO_TICKS(100U));
    }

    for (;;)
    {
        int listen_sock = lwip_socket(AF_INET, SOCK_STREAM, 0);
        if (listen_sock < 0)
        {
            vTaskDelay(pdMS_TO_TICKS(1000U));
            continue;
        }

        int reuse = 1;
        (void)lwip_setsockopt(listen_sock, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

        struct sockaddr_in addr;
        memset(&addr, 0, sizeof(addr));
        addr.sin_family = AF_INET;
        addr.sin_port = htons(APP_MODBUS_TCP_PORT);
        addr.sin_addr.s_addr = htonl(INADDR_ANY);

        if ((lwip_bind(listen_sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) ||
            (lwip_listen(listen_sock, 2) < 0))
        {
            (void)lwip_close(listen_sock);
            vTaskDelay(pdMS_TO_TICKS(1000U));
            continue;
        }

        s_stats.listening = true;
        bsp_uart_printf("\r\n[MB-TCP] Listening on port %u...\r\nrtu> ", (unsigned)APP_MODBUS_TCP_PORT);

        for (;;)
        {
            struct sockaddr_in cli_addr;
            socklen_t cli_len = sizeof(cli_addr);

            int client_sock = lwip_accept(listen_sock, (struct sockaddr *)&cli_addr, &cli_len);
            if (client_sock < 0)
            {
                vTaskDelay(pdMS_TO_TICKS(50U));
                continue;
            }

            s_stats.client_connected = true;
            s_stats.total_conns++;
            ip4addr_ntoa_r((const ip4_addr_t *)&cli_addr.sin_addr, s_stats.client_ip, sizeof(s_stats.client_ip));

            handle_client_session(client_sock);

            (void)lwip_close(client_sock);
            s_stats.client_connected = false;
            s_stats.client_ip[0] = '\0';
        }
    }
}

TaskHandle_t app_modbus_tcp_start(void)
{
    memset(&s_stats, 0, sizeof(s_stats));
    (void)xTaskCreate(
        task_tcp_entry,
        "task_tcp",
        APP_MODBUS_TCP_STACK_W,
        NULL,
        APP_MODBUS_TCP_PRIO,
        &s_task_tcp);
    return s_task_tcp;
}

void app_modbus_tcp_get_stats(app_modbus_tcp_stats_t *out)
{
    if (out != NULL)
    {
        *out = s_stats;
    }
}
