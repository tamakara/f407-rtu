#ifndef BSP_WDG_H
#define BSP_WDG_H

#include <stdint.h>

typedef enum
{
  BSP_RESET_UNKNOWN = 0,
  BSP_RESET_POWER_ON,
  BSP_RESET_PIN,
  BSP_RESET_SOFTWARE,
  BSP_RESET_IWDG,
  BSP_RESET_WWDG,
  BSP_RESET_LOW_POWER
} bsp_reset_cause_t;

/* 开机初始化：调试暂停冻结看门狗 + 读取并清除 RCC->CSR 复位源 + 首次喂狗 */
void bsp_wdg_init(void);

/* 刷新硬件独立看门狗（2.0 s 倒计时归位） */
void bsp_wdg_feed(void);

/* 查询本次上电捕获的复位原因与原始 RCC->CSR 寄存器值 */
bsp_reset_cause_t bsp_wdg_get_reset_cause(void);
uint32_t bsp_wdg_get_raw_csr(void);
const char *bsp_wdg_reset_cause_str(bsp_reset_cause_t cause);

#endif /* BSP_WDG_H */
