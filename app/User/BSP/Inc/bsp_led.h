#ifndef BSP_LED_H
#define BSP_LED_H

#include <stdint.h>

typedef enum
{
  BSP_LED_0 = 0,
  BSP_LED_1 = 1
} bsp_led_id_t;

void bsp_led_on(bsp_led_id_t id);
void bsp_led_off(bsp_led_id_t id);
void bsp_led_toggle(bsp_led_id_t id);

#endif /* BSP_LED_H */
