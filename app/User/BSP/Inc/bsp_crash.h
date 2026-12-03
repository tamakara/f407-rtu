#ifndef BSP_CRASH_H
#define BSP_CRASH_H

#include <stdbool.h>
#include <stdint.h>

#define BSP_CRASH_MAGIC 0xCAFEBABEUL

/* 崩溃现场黑匣子记录（同时用于 .noinit SRAM 与 SPI Flash 持久化） */
typedef struct
{
  uint32_t magic;
  uint32_t seq;
  uint32_t uptime_ms;
  uint32_t exc_return;
  uint32_t stacked_sp;
  uint32_t r0;
  uint32_t r1;
  uint32_t r2;
  uint32_t r3;
  uint32_t r12;
  uint32_t lr;
  uint32_t pc;
  uint32_t xpsr;
  uint32_t cfsr;
  uint32_t hfsr;
  uint32_t dfsr;
  uint32_t mmfar;
  uint32_t bfar;
  uint32_t afsr;
  uint32_t crc32;
} bsp_crash_record_t;

/* 在 HardFault_Handler 中第一时间调用：抓栈帧写入 .noinit 并立即软重启 */
void bsp_crash_hardfault_capture(uint32_t exc_return, uint32_t psp, uint32_t msp);

/* 开机检测 .noinit 中是否有刚发生的未归档崩溃记录（读出后自动清除 .noinit 标志） */
bool bsp_crash_take_pending(bsp_crash_record_t *out_rec);

/* 通用记录校验与 CRC32 计算（供 App 层校验 SPI Flash 黑匣子使用） */
bool bsp_crash_validate(const bsp_crash_record_t *rec);
uint32_t bsp_crash_calc_crc32(const void *data, uint32_t len);

#endif /* BSP_CRASH_H */
