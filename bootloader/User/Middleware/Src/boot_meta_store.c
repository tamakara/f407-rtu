#include "boot_meta_store.h"
#include "boot_flash.h"
#include "stm32f4xx_hal.h"

#include <stddef.h>
#include <string.h>

/* ==================== 标准 IEEE 802.3 CRC32 (零查表极简版) ==================== */
uint32_t boot_crc32_update(uint32_t crc, const uint8_t *data, size_t len)
{
    size_t i;
    uint8_t bit;

    crc = ~crc;
    for (i = 0U; i < len; i++)
    {
        crc ^= (uint32_t)data[i];
        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 1UL) != 0UL)
            {
                crc = (crc >> 1U) ^ 0xEDB88320UL;
            }
            else
            {
                crc >>= 1U;
            }
        }
    }
    return ~crc;
}

uint32_t boot_crc32_calc(const uint8_t *data, size_t len)
{
    return boot_crc32_update(0UL, data, len);
}

/* ==================== BootMeta 合法性检查 ==================== */
bool boot_meta_is_valid(const boot_meta_t *meta)
{
    uint32_t expected_crc;

    if (meta == NULL)
    {
        return false;
    }

    if ((meta->magic != BOOT_META_MAGIC) ||
        (meta->struct_ver != BOOT_META_STRUCT_VER))
    {
        return false;
    }

    if ((meta->active_slot >= BOOT_SLOT_COUNT) ||
        (meta->state > BOOT_STATE_PENDING_VERIFY) ||
        (meta->last_boot_slot >= BOOT_SLOT_COUNT))
    {
        return false;
    }

    if ((meta->slot_size[BOOT_SLOT_A] > BOOT_SLOT_SIZE) ||
        (meta->slot_size[BOOT_SLOT_B] > BOOT_SLOT_SIZE))
    {
        return false;
    }

    expected_crc = boot_crc32_calc((const uint8_t *)meta, offsetof(boot_meta_t, meta_crc32));
    return (expected_crc == meta->meta_crc32);
}

static void boot_meta_fill_default(boot_meta_t *out)
{
    memset(out, 0, sizeof(*out));
    out->magic                   = BOOT_META_MAGIC;
    out->struct_ver              = BOOT_META_STRUCT_VER;
    out->seq                     = 0U;
    out->active_slot             = BOOT_SLOT_A;
    out->state                   = BOOT_STATE_CONFIRMED;
    out->trials_left             = 0U;
    out->slot_size[BOOT_SLOT_A]  = 0U;
    out->slot_size[BOOT_SLOT_B]  = 0U;
    out->slot_crc32[BOOT_SLOT_A] = BOOT_CRC_BYPASS_DEV;
    out->slot_crc32[BOOT_SLOT_B] = BOOT_CRC_BYPASS_DEV;
    out->last_boot_slot          = BOOT_SLOT_A;
    out->rollback_count          = 0U;
    out->meta_crc32              = boot_crc32_calc((const uint8_t *)out,
                                                   offsetof(boot_meta_t, meta_crc32));
}

bool boot_meta_load(boot_meta_t *out, uint8_t *active_copy)
{
    boot_meta_t copy_a;
    boot_meta_t copy_b;
    bool valid_a;
    bool valid_b;

    if (out == NULL)
    {
        return false;
    }

    memcpy(&copy_a, (const void *)BOOT_META_A_ADDR, sizeof(copy_a));
    memcpy(&copy_b, (const void *)BOOT_META_B_ADDR, sizeof(copy_b));

    valid_a = boot_meta_is_valid(&copy_a);
    valid_b = boot_meta_is_valid(&copy_b);

    if (valid_a && valid_b)
    {
        /* 两份都合法: 比较 seq 序号 (无符号差值判新, 兼容未来回绕) */
        if ((int32_t)(copy_b.seq - copy_a.seq) > 0)
        {
            *out = copy_b;
            if (active_copy != NULL) { *active_copy = BOOT_META_COPY_B; }
        }
        else
        {
            *out = copy_a;
            if (active_copy != NULL) { *active_copy = BOOT_META_COPY_A; }
        }
        return true;
    }

    if (valid_a)
    {
        *out = copy_a;
        if (active_copy != NULL) { *active_copy = BOOT_META_COPY_A; }
        return true;
    }

    if (valid_b)
    {
        *out = copy_b;
        if (active_copy != NULL) { *active_copy = BOOT_META_COPY_B; }
        return true;
    }

    boot_meta_fill_default(out);
    if (active_copy != NULL) { *active_copy = BOOT_META_COPY_NONE; }
    return false;
}

bool boot_meta_save(boot_meta_t *meta)
{
    boot_meta_t current;
    uint8_t current_copy = BOOT_META_COPY_NONE;
    uint32_t target_sector;
    uint32_t target_addr;

    if (meta == NULL)
    {
        return false;
    }

    /* 查找当前正在生效的副本, 决定本次写到另一份扇区(写时复制, 绝不破坏旧备份) */
    (void)boot_meta_load(&current, &current_copy);

    if (current_copy == BOOT_META_COPY_A)
    {
        target_sector = FLASH_SECTOR_3;
        target_addr   = BOOT_META_B_ADDR;
    }
    else
    {
        target_sector = FLASH_SECTOR_2;
        target_addr   = BOOT_META_A_ADDR;
    }

    meta->magic      = BOOT_META_MAGIC;
    meta->struct_ver = BOOT_META_STRUCT_VER;
    meta->seq       += 1U;
    meta->meta_crc32 = boot_crc32_calc((const uint8_t *)meta,
                                       offsetof(boot_meta_t, meta_crc32));

    if (!boot_flash_erase_sector(target_sector))
    {
        return false;
    }

    return boot_flash_write(target_addr, (const uint8_t *)meta, sizeof(*meta));
}
