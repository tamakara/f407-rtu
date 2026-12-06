#ifndef BSP_IO_H
#define BSP_IO_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
  BSP_LED_0 = 0,
  BSP_LED_1 = 1
} bsp_led_id_t;

typedef enum
{
  BSP_KEY_0 = 0,    /* PE4: 人工确认/清除故障锁死 (低有效) */
  BSP_KEY_1 = 1,    /* PE3: 硬件一键注入瞬态故障 (低有效) */
  BSP_KEY_2 = 2,    /* PE2: 硬件一键注入持久故障 (低有效) */
  BSP_KEY_WKUP = 3  /* PA0: 一键重启进入 Bootloader 救援壳 (高有效) */
} bsp_key_id_t;

#define BSP_KEY_MASK_0    (1U << 0U)
#define BSP_KEY_MASK_1    (1U << 1U)
#define BSP_KEY_MASK_2    (1U << 2U)
#define BSP_KEY_MASK_WKUP (1U << 3U)

/* LED 控制（低电平点亮） */
void bsp_led_on(bsp_led_id_t id);
void bsp_led_off(bsp_led_id_t id);
void bsp_led_toggle(bsp_led_id_t id);

/* 蜂鸣器控制（PF8 经三极管驱动，高电平发声） */
void bsp_beep_on(void);
void bsp_beep_off(void);
void bsp_beep_toggle(void);

/* 按键即时读取与周期边沿消抖检测（需按固定周期调用，如 50~100 ms） */
bool bsp_key_is_pressed(bsp_key_id_t id);
uint8_t bsp_key_poll_pressed_mask(void);

#endif /* BSP_IO_H */
