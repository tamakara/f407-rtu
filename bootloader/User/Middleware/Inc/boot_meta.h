#ifndef BOOT_META_H
#define BOOT_META_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

/* ==================== STM32F407ZGT6 1 MB Flash 分区表 ==================== */
/* Sector 0-1  (32 KB): Bootloader (永不自擦) */
#define BOOT_FLASH_BASE         0x08000000UL
#define BOOT_FLASH_SIZE         (32UL * 1024UL)

/* Sector 2    (16 KB): BootMeta_A (双份乒乓元数据 A) */
#define BOOT_META_A_ADDR        0x08008000UL
#define BOOT_META_SECTOR_SIZE   (16UL * 1024UL)

/* Sector 3    (16 KB): BootMeta_B (双份乒乓元数据 B) */
#define BOOT_META_B_ADDR        0x0800C000UL

/* Sector 4    (64 KB): 保留 / 参数区 */
#define BOOT_PARAM_ADDR         0x08010000UL
#define BOOT_PARAM_SIZE         (64UL * 1024UL)

/* Sector 5-7  (384 KB): App Slot A (XIP 槽位 A) */
#define BOOT_SLOT_A_ADDR        0x08020000UL
#define BOOT_SLOT_SIZE          (384UL * 1024UL)

/* Sector 8-10 (384 KB): App Slot B (XIP 槽位 B) */
#define BOOT_SLOT_B_ADDR        0x08080000UL

/* Sector 11   (128 KB): 保留区 */
#define BOOT_RESERVED_ADDR      0x080E0000UL

/* ==================== CCMRAM 末 256 B 固定共享区 (跨版本永不漂移) ==================== */
#define BOOT_CRASH_RAM_ADDR        0x1000FF00UL /* 0x1000FF00..0x1000FFEF (240B): HardFault 遗言固定区 */
#define BOOT_CSR_MAGIC_ADDR        0x1000FFF4UL /* 4B: Bootloader 透传 RCC->CSR 有效标志 */
#define BOOT_CSR_MAILBOX_ADDR      0x1000FFF8UL /* 4B: Bootloader 跳前保存的原始 RCC->CSR */
#define BOOT_RESCUE_MAILBOX_ADDR   0x1000FFFCUL /* 4B: App 软复位请求进救援壳信箱 */

#define BOOT_CSR_MAILBOX_MAGIC     0xC5A1E700UL
#define BOOT_RESCUE_MAILBOX_MAGIC  0xB007CAFEUL

/* ==================== 槽位与状态常量 ==================== */
#define BOOT_SLOT_A                 0U
#define BOOT_SLOT_B                 1U
#define BOOT_SLOT_COUNT             2U

#define BOOT_STATE_CONFIRMED        0U  /* 当前槽位已自检确认稳定 */
#define BOOT_STATE_PENDING_VERIFY   1U  /* 新升级槽位待试跑确认 */

#define BOOT_META_MAGIC             0x544F4F42UL /* ASCII "BOOT" */
#define BOOT_META_STRUCT_VER        1U           /* 结构版本号, bootloader/app 同步 */
#define BOOT_DEFAULT_TRIALS         3U           /* 新固件默认试跑机会次数 */
#define BOOT_CRC_BYPASS_DEV         0xFFFFFFFFUL /* 调试占位: 仅验向量表, 跳过整包CRC */

/*
 * 64 字节固定元数据结构体 (Bootloader 与 App 两边各自保留一份完全一致的定义)
 * 若后续修改字段, 务必同步更新两工程并递增 BOOT_META_STRUCT_VER。
 */
typedef struct
{
    uint32_t magic;                        /* 固定为 BOOT_META_MAGIC */
    uint32_t struct_ver;                   /* 固定为 BOOT_META_STRUCT_VER */
    uint32_t seq;                          /* 严格递增提交号, 双份都合法时谁大认谁 */
    uint32_t active_slot;                  /* 0=Slot A, 1=Slot B */
    uint32_t state;                        /* 0=CONFIRMED, 1=PENDING_VERIFY */
    uint32_t trials_left;                  /* PENDING_VERIFY 剩余试跑次数 */
    uint32_t slot_size[BOOT_SLOT_COUNT];   /* 各槽位固件有效字节数 */
    uint32_t slot_crc32[BOOT_SLOT_COUNT];  /* 各槽位 IEEE CRC32 (0xFFFFFFFF=开发跳过) */
    uint32_t last_boot_slot;               /* 上次尝试引导的槽位 */
    uint32_t rollback_count;               /* 历史累计自动回滚次数 */
    uint32_t reserved[3];                  /* 保留对齐至 64 字节 */
    uint32_t meta_crc32;                   /* 前 60 字节的 IEEE CRC32 */
} boot_meta_t;

_Static_assert(sizeof(boot_meta_t) == 64U, "boot_meta_t must be 64 bytes");

static inline uint32_t boot_slot_to_addr(uint32_t slot)
{
    return (slot == BOOT_SLOT_B) ? BOOT_SLOT_B_ADDR : BOOT_SLOT_A_ADDR;
}

static inline uint32_t boot_other_slot(uint32_t slot)
{
    return (slot == BOOT_SLOT_A) ? BOOT_SLOT_B : BOOT_SLOT_A;
}

/* 标准 IEEE 802.3 CRC32 (多项式 0xEDB88320, 与 Python zlib.crc32 一致) */
uint32_t boot_crc32_update(uint32_t crc, const uint8_t *data, size_t len);
uint32_t boot_crc32_calc(const uint8_t *data, size_t len);

#endif /* BOOT_META_H */
