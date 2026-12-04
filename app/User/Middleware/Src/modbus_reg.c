#include "modbus_reg.h"

#include <stddef.h>
#include <string.h>

static uint16_t s_input_regs[MB_INPUT_REG_COUNT];
static uint16_t s_holding_regs[MB_HOLDING_REG_COUNT];

static modbus_lock_fn_t s_lock_fn = NULL;
static modbus_lock_fn_t s_unlock_fn = NULL;
static modbus_write_cb_t s_write_cb = NULL;

static void reg_lock(void)
{
    if (s_lock_fn != NULL)
    {
        s_lock_fn();
    }
}

static void reg_unlock(void)
{
    if (s_unlock_fn != NULL)
    {
        s_unlock_fn();
    }
}

void modbus_reg_init(void)
{
    memset(s_input_regs, 0, sizeof(s_input_regs));
    memset(s_holding_regs, 0, sizeof(s_holding_regs));

    /* 设置保持寄存器出厂默认值 */
    s_holding_regs[MB_HR_IIR_ALPHA_X1000] = 80U;   /* alpha = 0.08 */
    s_holding_regs[MB_HR_CTRL_CMD]        = 0U;
    s_holding_regs[MB_HR_ALARM_THRESH_MV] = 3000U; /* 3000 mV */
}

void modbus_reg_set_lock_hooks(modbus_lock_fn_t lock_fn, modbus_lock_fn_t unlock_fn)
{
    s_lock_fn = lock_fn;
    s_unlock_fn = unlock_fn;
}

void modbus_reg_set_write_cb(modbus_write_cb_t cb)
{
    s_write_cb = cb;
}

void modbus_reg_update_inputs(const uint16_t values[MB_INPUT_REG_COUNT])
{
    if (values == NULL)
    {
        return;
    }

    reg_lock();
    memcpy(s_input_regs, values, sizeof(s_input_regs));
    reg_unlock();
}

void modbus_reg_sync_holding(uint16_t addr, uint16_t val)
{
    if (addr >= MB_HOLDING_REG_COUNT)
    {
        return;
    }

    reg_lock();
    s_holding_regs[addr] = val;
    reg_unlock();
}

bool modbus_reg_read_inputs(uint16_t start_addr, uint16_t qty, uint16_t *out_buf)
{
    if ((out_buf == NULL) || (qty == 0U) ||
        (start_addr >= MB_INPUT_REG_COUNT) ||
        (qty > (MB_INPUT_REG_COUNT - start_addr)))
    {
        return false;
    }

    reg_lock();
    memcpy(out_buf, &s_input_regs[start_addr], (size_t)qty * sizeof(uint16_t));
    reg_unlock();
    return true;
}

bool modbus_reg_read_holdings(uint16_t start_addr, uint16_t qty, uint16_t *out_buf)
{
    if ((out_buf == NULL) || (qty == 0U) ||
        (start_addr >= MB_HOLDING_REG_COUNT) ||
        (qty > (MB_HOLDING_REG_COUNT - start_addr)))
    {
        return false;
    }

    reg_lock();
    memcpy(out_buf, &s_holding_regs[start_addr], (size_t)qty * sizeof(uint16_t));
    reg_unlock();
    return true;
}

bool modbus_reg_write_holding(uint16_t addr, uint16_t val)
{
    uint16_t store_val = val;

    if (addr >= MB_HOLDING_REG_COUNT)
    {
        return false;
    }

    /* 先在锁外执行业务合法性校验与副作用(避免与状态机/ADC 锁嵌套死锁) */
    if (s_write_cb != NULL)
    {
        if (!s_write_cb(addr, &store_val))
        {
            return false;
        }
    }

    reg_lock();
    s_holding_regs[addr] = store_val;
    reg_unlock();
    return true;
}

bool modbus_reg_write_holdings(uint16_t start_addr, uint16_t qty, const uint16_t *values)
{
    uint16_t i;

    if ((values == NULL) || (qty == 0U) ||
        (start_addr >= MB_HOLDING_REG_COUNT) ||
        (qty > (MB_HOLDING_REG_COUNT - start_addr)))
    {
        return false;
    }

    for (i = 0U; i < qty; i++)
    {
        if (!modbus_reg_write_holding((uint16_t)(start_addr + i), values[i]))
        {
            return false;
        }
    }

    return true;
}
