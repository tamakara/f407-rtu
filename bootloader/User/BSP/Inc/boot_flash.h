#ifndef BOOT_FLASH_H
#define BOOT_FLASH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 擦除单个内部 Flash 扇区 (禁止擦除 Sector 0-1 Bootloader 自身) */
bool boot_flash_erase_sector(uint32_t sector_id);

/* 擦除整个 App 槽位 (Slot A: Sector 5-7, Slot B: Sector 8-10), 每扇区擦除前后自动喂狗 */
bool boot_flash_erase_slot(uint32_t slot);

/* 向内部 Flash 写入数据并回读校验 (自动禁止写入 Bootloader 区域) */
bool boot_flash_write(uint32_t dst_addr, const uint8_t *src, size_t len);

#endif /* BOOT_FLASH_H */
