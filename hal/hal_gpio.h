#ifndef HAL_GPIO_H
#define HAL_GPIO_H

#include <stdbool.h>

void hal_gpio_init(unsigned int pin, bool is_out);
void hal_gpio_write(unsigned int pin, bool state);
bool hal_gpio_read(unsigned int pin);
void hal_gpio_toggle(unsigned int pin);

#endif // HAL_GPIO_H
