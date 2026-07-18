#ifndef HAL_TIMER_H
#define HAL_TIMER_H

#include <stdint.h>

void hal_timer_init(void);
uint32_t hal_timer_get_ms(void);
uint64_t hal_timer_get_us(void);
void hal_timer_delay_ms(uint32_t ms);
void hal_timer_delay_us(uint64_t us);

#endif // HAL_TIMER_H
