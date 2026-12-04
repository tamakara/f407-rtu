#include "boot_flash.h"
#include "boot_meta.h"
#include "iwdg.h"
#include "stm32f4xx_hal.h"

#include <string.h>

#define BOOT_FLASH_END_ADDR   0x08100000UL /* STM32F407ZGT6 1 MB Flash 末地址 */

static void boot_flash_feed_wdg(void)
{
    (void)HAL_IWDG_Refresh(&hiwdg);
}

bool boot_flash_erase_sector(uint32_t sector_id)
{
    FLASH_EraseInitTypeDef erase_init;
    uint32_t sector_error = 0U;
    HAL_StatusTypeDef status;

    /* 硬件安全红线: 绝不允许擦除 Sector 0 / 1 (Bootloader 自身所在区域) */
    if ((sector_id < FLASH_SECTOR_2) || (sector_id > FLASH_SECTOR_11))
    {
        return false;
    }

    boot_flash_feed_wdg();

    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        return false;
    }

    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP    | FLASH_FLAG_OPERR  |
                           FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR |
                           FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

    memset(&erase_init, 0, sizeof(erase_init));
    erase_init.TypeErase    = FLASH_TYPEERASE_SECTORS;
    erase_init.VoltageRange = FLASH_VOLTAGE_RANGE_3; /* 2.7V~3.6V, 32-bit 并行擦写 */
    erase_init.Sector       = sector_id;
    erase_init.NbSectors    = 1U;

    status = HAL_FLASHEx_Erase(&erase_init, &sector_error);
    (void)HAL_FLASH_Lock();

    boot_flash_feed_wdg();

    return (status == HAL_OK) && (sector_error == 0xFFFFFFFFUL);
}

bool boot_flash_erase_slot(uint32_t slot)
{
    uint32_t start_sector;
    uint32_t i;

    if (slot == BOOT_SLOT_A)
    {
        start_sector = FLASH_SECTOR_5; /* Sector 5, 6, 7 = 3 * 128 KB = 384 KB */
    }
    else if (slot == BOOT_SLOT_B)
    {
        start_sector = FLASH_SECTOR_8; /* Sector 8, 9, 10 = 3 * 128 KB = 384 KB */
    }
    else
    {
        return false;
    }

    /*
     * 必须逐扇区擦除并在间隙喂狗:
     * STM32F407 单个 128 KB 扇区最大擦除时间约 1~2 s, 若一次传 NbSectors=3
     * 连续阻塞 3~6 s 会触发 3 s IWDG 看门狗复位。
     */
    for (i = 0U; i < 3U; i++)
    {
        if (!boot_flash_erase_sector(start_sector + i))
        {
            return false;
        }
    }

    return true;
}

bool boot_flash_write(uint32_t dst_addr, const uint8_t *src, size_t len)
{
    size_t offset = 0U;
    HAL_StatusTypeDef status = HAL_OK;

    if ((src == NULL) || (len == 0U))
    {
        return false;
    }

    /* 严禁越界写到 Bootloader 自身或超出 1 MB 片上 Flash */
    if ((dst_addr < BOOT_META_A_ADDR) ||
        (dst_addr >= BOOT_FLASH_END_ADDR) ||
        (len > (BOOT_FLASH_END_ADDR - dst_addr)))
    {
        return false;
    }

    boot_flash_feed_wdg();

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

        /* 地址 4 字节对齐且剩余 >= 4 字节时, 按 32-bit Word 写入提速 4 倍 */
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
            boot_flash_feed_wdg();
        }
    }

    (void)HAL_FLASH_Lock();
    boot_flash_feed_wdg();

    if (status != HAL_OK)
    {
        return false;
    }

    /* 写后回读校验, 防止电压波动或未擦干净导致静默位翻转 */
    return (memcmp((const void *)dst_addr, src, len) == 0);
}
