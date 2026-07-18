#include "hal_gpio.h"
#include "pico/stdlib.h"
#include "hardware/gpio.h"

void hal_gpio_init(unsigned int pin, bool is_out) {
    gpio_init(pin);
    gpio_set_dir(pin, is_out ? GPIO_OUT : GPIO_IN);
}

void hal_gpio_write(unsigned int pin, bool state) {
    gpio_put(pin, state);
}

bool hal_gpio_read(unsigned int pin) {
    return gpio_get(pin);
}

void hal_gpio_toggle(unsigned int pin) {
    gpio_put(pin, !gpio_get(pin));
}
