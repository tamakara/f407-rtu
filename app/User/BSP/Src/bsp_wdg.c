#include "bsp_wdg.h"
#include "boot_meta.h"
#include "iwdg.h"
#include "main.h"

#define RCC_CSR_ALL_RST_FLAGS                                                  \
  (RCC_CSR_LPWRRSTF | RCC_CSR_WWDGRSTF | RCC_CSR_IWDGRSTF | RCC_CSR_SFTRSTF | \
   RCC_CSR_PORRSTF  | RCC_CSR_PINRSTF  | RCC_CSR_BORRSTF)

static bsp_reset_cause_t s_reset_cause = BSP_RESET_UNKNOWN;
static uint32_t s_raw_csr = 0U;

void bsp_wdg_init(void)
{
  /* 仿真调试打断点暂停 CPU 时自动冻结 IWDG，防止单步调试被看门狗误咬复位 */
  __HAL_DBGMCU_FREEZE_IWDG();

  /* 1. 留存原始 RCC->CSR 寄存器:
   *    Bootloader 跳转前调用 HAL_RCC_DeInit() 会清除硬件复位标志,
   *    若硬件标志已清零但 CCMRAM 信箱有效, 则优先取 Bootloader 透传的真实 CSR */
  uint32_t hw_csr = RCC->CSR;
  volatile uint32_t *csr_magic = (volatile uint32_t *)BOOT_CSR_MAGIC_ADDR;
  volatile uint32_t *csr_box   = (volatile uint32_t *)BOOT_CSR_MAILBOX_ADDR;

  if ((hw_csr & RCC_CSR_ALL_RST_FLAGS) != 0UL)
  {
    s_raw_csr = hw_csr;
  }
  else if (*csr_magic == BOOT_CSR_MAILBOX_MAGIC)
  {
    s_raw_csr  = *csr_box;
    *csr_magic = 0UL;
  }
  else
  {
    s_raw_csr = hw_csr;
  }

  /* 注意：STM32 上电或软件/看门狗复位时往往会同时置位 PINRSTF，
   * 因此必须优先判定 IWDG / WWDG / SFTRST / POR，最后再兜底 PINRST */
  if ((s_raw_csr & RCC_CSR_IWDGRSTF) != 0UL)
  {
    s_reset_cause = BSP_RESET_IWDG;
  }
  else if ((s_raw_csr & RCC_CSR_WWDGRSTF) != 0UL)
  {
    s_reset_cause = BSP_RESET_WWDG;
  }
  else if ((s_raw_csr & RCC_CSR_SFTRSTF) != 0UL)
  {
    s_reset_cause = BSP_RESET_SOFTWARE;
  }
  else if ((s_raw_csr & RCC_CSR_LPWRRSTF) != 0UL)
  {
    s_reset_cause = BSP_RESET_LOW_POWER;
  }
  else if ((s_raw_csr & (RCC_CSR_PORRSTF | RCC_CSR_BORRSTF)) != 0UL)
  {
    s_reset_cause = BSP_RESET_POWER_ON;
  }
  else if ((s_raw_csr & RCC_CSR_PINRSTF) != 0UL)
  {
    s_reset_cause = BSP_RESET_PIN;
  }
  else
  {
    s_reset_cause = BSP_RESET_UNKNOWN;
  }

  /* 2. 立即清除硬件复位标志，否则历史标志会一直累积到下次重启 */
  __HAL_RCC_CLEAR_RESET_FLAGS();

  /* 3. 初始化后立刻喂一次狗 */
  bsp_wdg_feed();
}

void bsp_wdg_feed(void)
{
  (void)HAL_IWDG_Refresh(&hiwdg);
}

bsp_reset_cause_t bsp_wdg_get_reset_cause(void)
{
  return s_reset_cause;
}

uint32_t bsp_wdg_get_raw_csr(void)
{
  return s_raw_csr;
}

const char *bsp_wdg_reset_cause_str(bsp_reset_cause_t cause)
{
  switch (cause)
  {
  case BSP_RESET_POWER_ON:
    return "POWER_ON (POR/BOR)";
  case BSP_RESET_PIN:
    return "EXT_PIN (NRST)";
  case BSP_RESET_SOFTWARE:
    return "SOFTWARE (NVIC_SystemReset)";
  case BSP_RESET_IWDG:
    return "IWDG_WATCHDOG";
  case BSP_RESET_WWDG:
    return "WWDG_WATCHDOG";
  case BSP_RESET_LOW_POWER:
    return "LOW_POWER";
  default:
    return "UNKNOWN";
  }
}
