#include "modbus_core.h"
#include "modbus_reg.h"

#include <stddef.h>

static uint16_t be16_read(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8U) | (uint16_t)p[1]);
}

static void be16_write(uint8_t *p, uint16_t val)
{
    p[0] = (uint8_t)(val >> 8U);
    p[1] = (uint8_t)(val & 0xFFU);
}

static size_t make_exception(uint8_t fc, uint8_t ex_code, uint8_t *rsp_pdu, size_t rsp_max)
{
    if (rsp_max < 2U)
    {
        return 0U;
    }
    rsp_pdu[0] = (uint8_t)(fc | 0x80U);
    rsp_pdu[1] = ex_code;
    return 2U;
}

size_t modbus_core_handle_pdu(const uint8_t *req_pdu, size_t req_len,
                              uint8_t *rsp_pdu, size_t rsp_max)
{
    uint8_t fc;

    if ((req_pdu == NULL) || (rsp_pdu == NULL) || (req_len == 0U) || (rsp_max < 2U))
    {
        return 0U;
    }

    fc = req_pdu[0];

    switch (fc)
    {
    case MB_FC_READ_HOLDING_REGS:
    case MB_FC_READ_INPUT_REGS:
    {
        uint16_t start_addr;
        uint16_t qty;
        uint16_t max_regs;
        uint16_t reg_buf[125];
        uint16_t i;
        bool ok;

        if (req_len != 5U)
        {
            return make_exception(fc, MB_EX_ILLEGAL_DATA_VALUE, rsp_pdu, rsp_max);
        }

        start_addr = be16_read(&req_pdu[1]);
        qty        = be16_read(&req_pdu[3]);

        /* Modbus 协议规范: 单次最多读 125 个 16-bit 寄存器 (250 字节载荷) */
        if ((qty == 0U) || (qty > 125U))
        {
            return make_exception(fc, MB_EX_ILLEGAL_DATA_VALUE, rsp_pdu, rsp_max);
        }

        max_regs = (fc == MB_FC_READ_HOLDING_REGS) ? MB_HOLDING_REG_COUNT : MB_INPUT_REG_COUNT;
        if ((start_addr >= max_regs) || (qty > (max_regs - start_addr)))
        {
            return make_exception(fc, MB_EX_ILLEGAL_DATA_ADDR, rsp_pdu, rsp_max);
        }

        if (rsp_max < (2U + ((size_t)qty * 2U)))
        {
            return make_exception(fc, MB_EX_SLAVE_DEVICE_FAIL, rsp_pdu, rsp_max);
        }

        if (fc == MB_FC_READ_HOLDING_REGS)
        {
            ok = modbus_reg_read_holdings(start_addr, qty, reg_buf);
        }
        else
        {
            ok = modbus_reg_read_inputs(start_addr, qty, reg_buf);
        }

        if (!ok)
        {
            return make_exception(fc, MB_EX_ILLEGAL_DATA_ADDR, rsp_pdu, rsp_max);
        }

        rsp_pdu[0] = fc;
        rsp_pdu[1] = (uint8_t)(qty * 2U);
        for (i = 0U; i < qty; i++)
        {
            be16_write(&rsp_pdu[2U + ((size_t)i * 2U)], reg_buf[i]);
        }
        return (2U + ((size_t)qty * 2U));
    }

    case MB_FC_WRITE_SINGLE_REG:
    {
        uint16_t addr;
        uint16_t val;

        if (req_len != 5U)
        {
            return make_exception(fc, MB_EX_ILLEGAL_DATA_VALUE, rsp_pdu, rsp_max);
        }

        addr = be16_read(&req_pdu[1]);
        val  = be16_read(&req_pdu[3]);

        if (addr >= MB_HOLDING_REG_COUNT)
        {
            return make_exception(fc, MB_EX_ILLEGAL_DATA_ADDR, rsp_pdu, rsp_max);
        }

        if (!modbus_reg_write_holding(addr, val))
        {
            return make_exception(fc, MB_EX_ILLEGAL_DATA_VALUE, rsp_pdu, rsp_max);
        }

        if (rsp_max < 5U)
        {
            return 0U;
        }

        /* 0x06 标准响应: 原样回显 5 字节请求 [0x06][addr_hi][addr_lo][val_hi][val_lo] */
        rsp_pdu[0] = MB_FC_WRITE_SINGLE_REG;
        be16_write(&rsp_pdu[1], addr);
        be16_write(&rsp_pdu[3], val);
        return 5U;
    }

    case MB_FC_WRITE_MULTI_REGS:
    {
        uint16_t start_addr;
        uint16_t qty;
        uint8_t byte_cnt;
        uint16_t vals[123];
        uint16_t i;

        if (req_len < 6U)
        {
            return make_exception(fc, MB_EX_ILLEGAL_DATA_VALUE, rsp_pdu, rsp_max);
        }

        start_addr = be16_read(&req_pdu[1]);
        qty        = be16_read(&req_pdu[3]);
        byte_cnt   = req_pdu[5];

        /* 0x10 协议规范: 最多写 123 个寄存器, 且 byte_cnt == qty * 2 == 剩余字节数 */
        if ((qty == 0U) || (qty > 123U) ||
            (byte_cnt != (uint8_t)(qty * 2U)) ||
            (req_len != (6U + (size_t)byte_cnt)))
        {
            return make_exception(fc, MB_EX_ILLEGAL_DATA_VALUE, rsp_pdu, rsp_max);
        }

        if ((start_addr >= MB_HOLDING_REG_COUNT) || (qty > (MB_HOLDING_REG_COUNT - start_addr)))
        {
            return make_exception(fc, MB_EX_ILLEGAL_DATA_ADDR, rsp_pdu, rsp_max);
        }

        for (i = 0U; i < qty; i++)
        {
            vals[i] = be16_read(&req_pdu[6U + ((size_t)i * 2U)]);
        }

        if (!modbus_reg_write_holdings(start_addr, qty, vals))
        {
            return make_exception(fc, MB_EX_ILLEGAL_DATA_VALUE, rsp_pdu, rsp_max);
        }

        if (rsp_max < 5U)
        {
            return 0U;
        }

        /* 0x10 标准响应: [0x10][start_hi][start_lo][qty_hi][qty_lo] */
        rsp_pdu[0] = MB_FC_WRITE_MULTI_REGS;
        be16_write(&rsp_pdu[1], start_addr);
        be16_write(&rsp_pdu[3], qty);
        return 5U;
    }

    default:
        return make_exception(fc, MB_EX_ILLEGAL_FUNCTION, rsp_pdu, rsp_max);
    }
}
