#ifndef MODBUS_RTU_CRC_H
#define MODBUS_RTU_CRC_H

#include <stddef.h>
#include <stdint.h>

/*
 * 纯 C 查表法 Modbus RTU CRC-16（多项式 0xA001，初值 0xFFFF，线上低字节在前）
 * 零 HAL / 零 RTOS 依赖，位于 Middleware 层。
 */
uint16_t modbus_rtu_crc16(const uint8_t *data, size_t len);

#endif /* MODBUS_RTU_CRC_H */
