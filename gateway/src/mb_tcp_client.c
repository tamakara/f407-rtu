#include "mb_tcp_client.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdio.h>
#include <string.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#define MBAP_LEN 7U

static bool send_all(int fd, const uint8_t *buf, size_t len)
{
    size_t sent = 0U;
    while (sent < len)
    {
        ssize_t n = send(fd, buf + sent, len - sent, MSG_NOSIGNAL);
        if (n <= 0)
        {
            if ((n < 0) && (errno == EINTR))
            {
                continue;
            }
            return false;
        }
        sent += (size_t)n;
    }
    return true;
}

static bool recv_exact(int fd, uint8_t *buf, size_t len)
{
    size_t got = 0U;
    while (got < len)
    {
        ssize_t n = recv(fd, buf + got, len - got, 0);
        if (n <= 0)
        {
            if ((n < 0) && (errno == EINTR))
            {
                continue;
            }
            return false;
        }
        got += (size_t)n;
    }
    return true;
}

void mb_tcp_init(mb_tcp_client_t *cli, const char *host, uint16_t port,
                 uint8_t unit_id, int timeout_ms)
{
    memset(cli, 0, sizeof(*cli));
    cli->sock_fd = -1;
    snprintf(cli->host, sizeof(cli->host), "%s", (host != NULL) ? host : "192.168.10.2");
    cli->port = port;
    cli->unit_id = unit_id;
    cli->timeout_ms = (timeout_ms > 0) ? timeout_ms : 1500;
}

bool mb_tcp_is_connected(const mb_tcp_client_t *cli)
{
    return (cli != NULL) && (cli->sock_fd >= 0);
}

void mb_tcp_disconnect(mb_tcp_client_t *cli)
{
    if ((cli != NULL) && (cli->sock_fd >= 0))
    {
        close(cli->sock_fd);
        cli->sock_fd = -1;
    }
}

bool mb_tcp_connect(mb_tcp_client_t *cli)
{
    int fd;
    int flags;
    struct sockaddr_in addr;

    mb_tcp_disconnect(cli);

    fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0)
    {
        return false;
    }

    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(cli->port);
    if (inet_pton(AF_INET, cli->host, &addr.sin_addr) != 1)
    {
        close(fd);
        return false;
    }

    /* 非阻塞 connect + select 超时: 避免拔网线时默认 SYN 重试卡死 127 秒 */
    flags = fcntl(fd, F_GETFL, 0);
    if ((flags < 0) || (fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0))
    {
        close(fd);
        return false;
    }

    int rc = connect(fd, (struct sockaddr *)&addr, sizeof(addr));
    if ((rc < 0) && (errno != EINPROGRESS))
    {
        close(fd);
        return false;
    }

    if (rc < 0)
    {
        fd_set wfds;
        struct timeval tv;
        FD_ZERO(&wfds);
        FD_SET(fd, &wfds);
        tv.tv_sec = cli->timeout_ms / 1000;
        tv.tv_usec = (cli->timeout_ms % 1000) * 1000;

        int sel = select(fd + 1, NULL, &wfds, NULL, &tv);
        if (sel <= 0)
        {
            close(fd);
            return false;
        }

        int so_err = 0;
        socklen_t err_len = sizeof(so_err);
        if ((getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_err, &err_len) < 0) || (so_err != 0))
        {
            close(fd);
            return false;
        }
    }

    /* 恢复阻塞模式并挂上收发超时 + TCP_NODELAY */
    if (fcntl(fd, F_SETFL, flags) < 0)
    {
        close(fd);
        return false;
    }

    int one = 1;
    struct timeval tv;
    tv.tv_sec = cli->timeout_ms / 1000;
    tv.tv_usec = (cli->timeout_ms % 1000) * 1000;
    (void)setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    (void)setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    (void)setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    cli->sock_fd = fd;
    return true;
}

static bool mb_transact(mb_tcp_client_t *cli, const uint8_t *req_pdu, size_t req_len,
                        uint8_t *rsp_pdu, size_t rsp_max, size_t *out_rsp_len)
{
    uint8_t tx[MBAP_LEN + 253U];
    uint8_t rx_hdr[MBAP_LEN];

    if (!mb_tcp_is_connected(cli) || (req_len == 0U) || (req_len > 253U))
    {
        return false;
    }

    cli->trans_id++;
    uint16_t tid = cli->trans_id;
    uint16_t mbap_len = (uint16_t)(req_len + 1U);

    tx[0] = (uint8_t)(tid >> 8U);
    tx[1] = (uint8_t)(tid & 0xFFU);
    tx[2] = 0x00U;
    tx[3] = 0x00U;
    tx[4] = (uint8_t)(mbap_len >> 8U);
    tx[5] = (uint8_t)(mbap_len & 0xFFU);
    tx[6] = cli->unit_id;
    memcpy(&tx[MBAP_LEN], req_pdu, req_len);

    if (!send_all(cli->sock_fd, tx, MBAP_LEN + req_len))
    {
        mb_tcp_disconnect(cli);
        return false;
    }

    if (!recv_exact(cli->sock_fd, rx_hdr, MBAP_LEN))
    {
        mb_tcp_disconnect(cli);
        return false;
    }

    uint16_t r_tid = (uint16_t)(((uint16_t)rx_hdr[0] << 8U) | rx_hdr[1]);
    uint16_t r_proto = (uint16_t)(((uint16_t)rx_hdr[2] << 8U) | rx_hdr[3]);
    uint16_t r_len = (uint16_t)(((uint16_t)rx_hdr[4] << 8U) | rx_hdr[5]);

    if ((r_tid != tid) || (r_proto != 0U) || (r_len < 2U) || ((size_t)(r_len - 1U) > rsp_max))
    {
        mb_tcp_disconnect(cli);
        return false;
    }

    size_t pdu_len = (size_t)(r_len - 1U);
    if (!recv_exact(cli->sock_fd, rsp_pdu, pdu_len))
    {
        mb_tcp_disconnect(cli);
        return false;
    }

    *out_rsp_len = pdu_len;
    return true;
}

bool mb_tcp_read_input_regs(mb_tcp_client_t *cli, uint16_t start_addr,
                            uint16_t qty, uint16_t *out_regs)
{
    uint8_t req[5];
    uint8_t rsp[253];
    size_t rsp_len = 0U;

    if ((out_regs == NULL) || (qty == 0U) || (qty > 125U))
    {
        return false;
    }

    req[0] = 0x04U;
    req[1] = (uint8_t)(start_addr >> 8U);
    req[2] = (uint8_t)(start_addr & 0xFFU);
    req[3] = (uint8_t)(qty >> 8U);
    req[4] = (uint8_t)(qty & 0xFFU);

    if (!mb_transact(cli, req, sizeof(req), rsp, sizeof(rsp), &rsp_len))
    {
        return false;
    }

    if ((rsp_len != (2U + ((size_t)qty * 2U))) || (rsp[0] != 0x04U) || (rsp[1] != (uint8_t)(qty * 2U)))
    {
        return false;
    }

    for (uint16_t i = 0U; i < qty; i++)
    {
        out_regs[i] = (uint16_t)(((uint16_t)rsp[2U + (i * 2U)] << 8U) | rsp[3U + (i * 2U)]);
    }
    return true;
}

bool mb_tcp_write_single_reg(mb_tcp_client_t *cli, uint16_t addr, uint16_t val)
{
    uint8_t req[5];
    uint8_t rsp[16];
    size_t rsp_len = 0U;

    req[0] = 0x06U;
    req[1] = (uint8_t)(addr >> 8U);
    req[2] = (uint8_t)(addr & 0xFFU);
    req[3] = (uint8_t)(val >> 8U);
    req[4] = (uint8_t)(val & 0xFFU);

    if (!mb_transact(cli, req, sizeof(req), rsp, sizeof(rsp), &rsp_len))
    {
        return false;
    }

    return (rsp_len == 5U) && (memcmp(req, rsp, 5U) == 0);
}
