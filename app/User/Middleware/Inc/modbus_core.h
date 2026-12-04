#ifndef MODBUS_CORE_H
#define MODBUS_CORE_H

#include <stddef.h>
#include <stdint.h>

/* 标准 Modbus 功能码 */
#define MB_FC_READ_HOLDING_REGS   0x03U
#define MB_FC_READ_INPUT_REGS     0x04U
#define MB_FC_WRITE_SINGLE_REG    0x06U
#define MB_FC_WRITE_MULTI_REGS    0x10U

/* 标准 Modbus 异常码 */
#define MB_EX_ILLEGAL_FUNCTION    0x01U
#define MB_EX_ILLEGAL_DATA_ADDR   0x02U
#define MB_EX_ILLEGAL_DATA_VALUE  0x03U
#define MB_EX_SLAVE_DEVICE_FAIL   0x04U

#define MB_MAX_PDU_LEN            253U /* 标准 Modbus 最大 PDU 长度 */

/*
 * 纯 C Modbus PDU 处理引擎 (零 HAL / 零 LwIP / 零 RTOS 依赖):
 * - 输入 req_pdu[0..req_len-1]: [FC][Data...]
 * - 输出 rsp_pdu[0..return-1] : 正常响应或异常响应 [FC|0x80][ExCode]
 * - 同时供 Step 8B (Modbus TCP) 与未来 Step 6 (RS485 Modbus RTU) 复用!
 */
size_t modbus_core_handle_pdu(const uint8_t *req_pdu, size_t req_len,
                              uint8_t *rsp_pdu, size_t rsp_max);

#endif /* MODBUS_CORE_H */
