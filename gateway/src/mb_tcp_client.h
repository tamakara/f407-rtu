#ifndef MB_TCP_CLIENT_H
#define MB_TCP_CLIENT_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    int sock_fd;
    char host[64];
    uint16_t port;
    uint8_t unit_id;
    uint16_t trans_id;
    int timeout_ms;
} mb_tcp_client_t;

void mb_tcp_init(mb_tcp_client_t *cli, const char *host, uint16_t port,
                 uint8_t unit_id, int timeout_ms);
bool mb_tcp_connect(mb_tcp_client_t *cli);
void mb_tcp_disconnect(mb_tcp_client_t *cli);
bool mb_tcp_is_connected(const mb_tcp_client_t *cli);

/* FC 0x04: 读输入寄存器 (Input Registers) */
bool mb_tcp_read_input_regs(mb_tcp_client_t *cli, uint16_t start_addr,
                            uint16_t qty, uint16_t *out_regs);

/* FC 0x06: 写单个保持寄存器 (Holding Register) */
bool mb_tcp_write_single_reg(mb_tcp_client_t *cli, uint16_t addr, uint16_t val);

#endif /* MB_TCP_CLIENT_H */
