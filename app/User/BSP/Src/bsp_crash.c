#include "bsp_crash.h"
#include "main.h"
#include <stddef.h>

/* 存放在链接脚本定义的 .noinit (NOLOAD) 段中：
 * 软重启 / 看门狗复位时 startup.s 不会将此区域清零，崩溃遗言得以跨重启存活 */
__attribute__((section(".noinit"), aligned(4))) static bsp_crash_record_t s_noinit_crash;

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
  uint32_t sp_addr = ((exc_return & 0x04UL) != 0UL) ? psp : msp;
  uint32_t next_seq = (s_noinit_crash.magic == BSP_CRASH_MAGIC) ? (s_noinit_crash.seq + 1UL) : 1UL;

  s_noinit_crash.magic = BSP_CRASH_MAGIC;
  s_noinit_crash.seq = next_seq;
  s_noinit_crash.uptime_ms = HAL_GetTick();
  s_noinit_crash.exc_return = exc_return;
  s_noinit_crash.stacked_sp = sp_addr;

  /* 仅当栈指针位于合法内部 SRAM (0x20000000..0x2001FFE0) 时解引用硬件压栈帧，
   * 防止栈彻底爆出 SRAM 边界导致二次崩溃 */
  if (sp_addr >= 0x20000000UL && sp_addr <= 0x2001FFE0UL)
  {
    const volatile uint32_t *frame = (const volatile uint32_t *)sp_addr;
    s_noinit_crash.r0 = frame[0];
    s_noinit_crash.r1 = frame[1];
    s_noinit_crash.r2 = frame[2];
    s_noinit_crash.r3 = frame[3];
    s_noinit_crash.r12 = frame[4];
    s_noinit_crash.lr = frame[5];
    s_noinit_crash.pc = frame[6];
    s_noinit_crash.xpsr = frame[7];
  }
  else
  {
    s_noinit_crash.r0 = 0U;
    s_noinit_crash.r1 = 0U;
    s_noinit_crash.r2 = 0U;
    s_noinit_crash.r3 = 0U;
    s_noinit_crash.r12 = 0U;
    s_noinit_crash.lr = 0U;
    s_noinit_crash.pc = 0U;
    s_noinit_crash.xpsr = 0U;
  }

  /* 捕获 Cortex-M4 内核故障状态与出错地址寄存器 */
  s_noinit_crash.cfsr = SCB->CFSR;
  s_noinit_crash.hfsr = SCB->HFSR;
  s_noinit_crash.dfsr = SCB->DFSR;
  s_noinit_crash.mmfar = SCB->MMFAR;
  s_noinit_crash.bfar = SCB->BFAR;
  s_noinit_crash.afsr = SCB->AFSR;

  s_noinit_crash.crc32 =
      bsp_crash_calc_crc32(&s_noinit_crash, (uint32_t)offsetof(bsp_crash_record_t, crc32));

  __DSB();
  __ISB();

  /* 立即软重启，让新系统将 .noinit 中的遗言安全落盘至 SPI Flash */
  NVIC_SystemReset();
  for (;;)
  {
  }
}

bool bsp_crash_take_pending(bsp_crash_record_t *out_rec)
{
  if (!bsp_crash_validate(&s_noinit_crash))
  {
    return false;
  }
  if (out_rec != NULL)
  {
    *out_rec = s_noinit_crash;
  }
  /* 消费后立即作废 magic，避免下次正常重启误报重复崩溃 */
  s_noinit_crash.magic = 0U;
  return true;
}
