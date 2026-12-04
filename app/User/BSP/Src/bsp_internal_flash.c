#include "bsp_internal_flash.h"
#include "boot_meta.h"
#include "bsp_wdg.h"
#include "stm32f4xx_hal.h"

#include <string.h>

#define INTERNAL_FLASH_END_ADDR   0x08100000UL

bool bsp_internal_flash_erase_sector(uint32_t sector_id)
{
    FLASH_EraseInitTypeDef erase_init;
    uint32_t sector_error = 0U;
    HAL_StatusTypeDef status;

    /* 安全红线: 绝不允许 App 擦除 Sector 0-1 (Bootloader) */
    if ((sector_id < FLASH_SECTOR_2) || (sector_id > FLASH_SECTOR_11))
    {
        return false;
    }

    bsp_wdg_feed();

    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        return false;
    }

    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP    | FLASH_FLAG_OPERR  |
                           FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR |
                           FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

    memset(&erase_init, 0, sizeof(erase_init));
    erase_init.TypeErase    = FLASH_TYPEERASE_SECTORS;
    erase_init.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    erase_init.Sector       = sector_id;
    erase_init.NbSectors    = 1U;

    status = HAL_FLASHEx_Erase(&erase_init, &sector_error);
    (void)HAL_FLASH_Lock();

    bsp_wdg_feed();

    return (status == HAL_OK) && (sector_error == 0xFFFFFFFFUL);
}

bool bsp_internal_flash_write(uint32_t dst_addr, const uint8_t *src, size_t len)
{
    size_t offset = 0U;
    HAL_StatusTypeDef status = HAL_OK;

    if ((src == NULL) || (len == 0U))
    {
        return false;
    }

    if ((dst_addr < BOOT_META_A_ADDR) ||
        (dst_addr >= INTERNAL_FLASH_END_ADDR) ||
        (len > (INTERNAL_FLASH_END_ADDR - dst_addr)))
    {
        return false;
    }

    bsp_wdg_feed();

    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        return false;
    }

    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP    | FLASH_FLAG_OPERR  |
                           FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR |
                           FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

    while (offset < len)
    {
        uint32_t cur_addr = dst_addr + (uint32_t)offset;

        if (((cur_addr & 0x3UL) == 0UL) && ((len - offset) >= 4U))
        {
            uint32_t word_val;
            memcpy(&word_val, &src[offset], sizeof(word_val));
            status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, cur_addr, word_val);
            if (status != HAL_OK)
            {
                break;
            }
            offset += 4U;
        }
        else
        {
            status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_BYTE, cur_addr, src[offset]);
            if (status != HAL_OK)
            {
                break;
            }
            offset += 1U;
        }

        if ((offset & 0xFFU) == 0U)
        {
            bsp_wdg_feed();
        }
    }

    (void)HAL_FLASH_Lock();
    bsp_wdg_feed();

    if (status != HAL_OK)
    {
        return false;
    }

    return (memcmp((const void *)dst_addr, src, len) == 0);
}
