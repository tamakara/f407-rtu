#include "bsp_crash.h"
#include "boot_meta.h"
#include "main.h"
#include <stddef.h>

/*
 * 固定存放在 CCMRAM 末 256 B 共享区起始地址 0x1000FF00 (占 80 B, 远低于 0x1000FFF4 信箱):
 * 1) 独立于主 SRAM .bss/栈, 软复位及 Bootloader 运行均不会清零或踩踏;
 * 2) 跨 Bootloader / App_A / App_B 版本地址绝对固定, 永不随全局变量增删而漂移;
 * 3) CCMRAM 仅 CPU D-Bus 可访, DMA 无法访问, 天然免疫异常 DMA 踩踏。
 */
_Static_assert(sizeof(bsp_crash_record_t) <= 0xF0U,
               "bsp_crash_record_t exceeds fixed CCMRAM crash slot");
#define CRASH_RAM_REC ((bsp_crash_record_t *)BOOT_CRASH_RAM_ADDR)

uint32_t bsp_crash_calc_crc32(const void *data, uint32_t len)
{
  const uint8_t *p = (const uint8_t *)data;
  uint32_t crc = 0xFFFFFFFFUL;

  for (uint32_t i = 0U; i < len; i++)
  {
    crc ^= (uint32_t)p[i];
    for (uint32_t b = 0U; b < 8U; b++)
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

bool bsp_crash_validate(const bsp_crash_record_t *rec)
{
  if (rec == NULL || rec->magic != BSP_CRASH_MAGIC)
  {
    return false;
  }
  uint32_t calc = bsp_crash_calc_crc32(rec, (uint32_t)offsetof(bsp_crash_record_t, crc32));
  return (calc == rec->crc32);
}

void bsp_crash_hardfault_capture(uint32_t exc_return, uint32_t psp, uint32_t msp)
{
  __disable_irq();

  /* EXC_RETURN 第 2 位 (0x04) == 1 表示案发在线程模式（使用任务栈 PSP），
   * == 0 表示案发在中断处理模式（使用主栈 MSP） */
  bsp_crash_record_t *rec = CRASH_RAM_REC;
  uint32_t sp_addr = ((exc_return & 0x04UL) != 0UL) ? psp : msp;
  uint32_t next_seq = (rec->magic == BSP_CRASH_MAGIC) ? (rec->seq + 1UL) : 1UL;

  rec->magic = BSP_CRASH_MAGIC;
  rec->seq = next_seq;
  rec->uptime_ms = HAL_GetTick();
  rec->exc_return = exc_return;
  rec->stacked_sp = sp_addr;

  /* 仅当栈指针位于合法内部 SRAM (0x20000000..0x2001FFE0) 时解引用硬件压栈帧，
   * 防止栈彻底爆出 SRAM 边界导致二次崩溃 */
  if (sp_addr >= 0x20000000UL && sp_addr <= 0x2001FFE0UL)
  {
    const volatile uint32_t *frame = (const volatile uint32_t *)sp_addr;
    rec->r0 = frame[0];
    rec->r1 = frame[1];
    rec->r2 = frame[2];
    rec->r3 = frame[3];
    rec->r12 = frame[4];
    rec->lr = frame[5];
    rec->pc = frame[6];
    rec->xpsr = frame[7];
  }
  else
  {
    rec->r0 = 0U;
    rec->r1 = 0U;
    rec->r2 = 0U;
    rec->r3 = 0U;
    rec->r12 = 0U;
    rec->lr = 0U;
    rec->pc = 0U;
    rec->xpsr = 0U;
  }

  /* 捕获 Cortex-M4 内核故障状态与出错地址寄存器 */
  rec->cfsr = SCB->CFSR;
  rec->hfsr = SCB->HFSR;
  rec->dfsr = SCB->DFSR;
  rec->mmfar = SCB->MMFAR;
  rec->bfar = SCB->BFAR;
  rec->afsr = SCB->AFSR;

  rec->crc32 =
      bsp_crash_calc_crc32(rec, (uint32_t)offsetof(bsp_crash_record_t, crc32));

  __DSB();
  __ISB();

  /* 立即软重启，让新系统将 CCMRAM 中的遗言安全落盘至 SPI Flash */
  NVIC_SystemReset();
  for (;;)
  {
  }
}

bool bsp_crash_take_pending(bsp_crash_record_t *out_rec)
{
  bsp_crash_record_t *rec = CRASH_RAM_REC;
  if (!bsp_crash_validate(rec))
  {
    return false;
  }
  if (out_rec != NULL)
  {
    *out_rec = *rec;
  }
  /* 消费后立即作废 magic，避免下次正常重启误报重复崩溃 */
  rec->magic = 0U;
  return true;
}
