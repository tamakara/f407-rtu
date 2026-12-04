#ifndef BOOT_CORE_H
#define BOOT_CORE_H

#include "boot_meta.h"
#include <stdbool.h>
#include <stdint.h>

/* Bootloader 主入口 (正常跳转后不返回; 若进入救援模式则循环服务命令行) */
void boot_core_run(void);

/* 校验指定槽位的向量表与(可选)整包 CRC32 是否合法 */
bool boot_is_app_valid(uint32_t slot, uint32_t expected_size, uint32_t expected_crc);

#endif /* BOOT_CORE_H */
