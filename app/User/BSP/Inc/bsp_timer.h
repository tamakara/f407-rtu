#ifndef BSP_TIMER_H
#define BSP_TIMER_H

#include <stdint.h>

void bsp_timer_us_init(void);
uint32_t bsp_timer_get_us(void);

#endif /* BSP_TIMER_H */
