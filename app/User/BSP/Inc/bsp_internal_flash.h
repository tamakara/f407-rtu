#ifndef BSP_INTERNAL_FLASH_H
#define BSP_INTERNAL_FLASH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 擦除单个内部 Flash 扇区 (严禁擦除 Sector 0-1 Bootloader 区域) */
bool bsp_internal_flash_erase_sector(uint32_t sector_id);

/* 向内部 Flash 写入数据并回读校验 (严禁写入 Bootloader 区域) */
bool bsp_internal_flash_write(uint32_t dst_addr, const uint8_t *src, size_t len);

#endif /* BSP_INTERNAL_FLASH_H */
