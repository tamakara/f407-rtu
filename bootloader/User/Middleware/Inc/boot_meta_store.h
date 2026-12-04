#ifndef BOOT_META_STORE_H
#define BOOT_META_STORE_H

#include "boot_meta.h"

#define BOOT_META_COPY_NONE   0xFFU
#define BOOT_META_COPY_A      0U
#define BOOT_META_COPY_B      1U

/* 校验一份 boot_meta_t 的魔法字、字段范围和 CRC32 是否全部合法 */
bool boot_meta_is_valid(const boot_meta_t *meta);

/*
 * 从双备份扇区 BootMeta_A / BootMeta_B 中读取最新合法的一份:
 * - 返回 true : 找到至少一份合法记录, *out 为 seq 更大的那份, *active_copy 返回 0(A) 或 1(B)
 * - 返回 false: 两份都无效(新片首次上电), *out 填充默认初始值, *active_copy 返回 BOOT_META_COPY_NONE
 */
bool boot_meta_load(boot_meta_t *out, uint8_t *active_copy);

/*
 * 乒乓写时复制提交(掉电安全):
 * 永远擦写另一份非当前生效扇区, 自动 seq++ 并重算 meta_crc32。
 */
bool boot_meta_save(boot_meta_t *meta);

#endif /* BOOT_META_STORE_H */
