#ifndef BOOT_CORE_H
#define BOOT_CORE_H

#include <stdbool.h>
#include <stdint.h>

/* 软复位进救援模式的 CCMRAM 末地址信箱 (不占常规 RAM, 软复位后保持) */
#define BOOT_RESCUE_MAILBOX_ADDR   0x1000FFFCUL
#define BOOT_RESCUE_MAILBOX_MAGIC  0xB007CAFEUL

/* Bootloader 主入口 (正常跳转后不返回; 若进入救援模式则循环服务命令行) */
void boot_core_run(void);

/* 校验指定槽位的向量表与(可选)整包 CRC32 是否合法 */
bool boot_is_app_valid(uint32_t slot, uint32_t expected_size, uint32_t expected_crc);

#endif /* BOOT_CORE_H */
