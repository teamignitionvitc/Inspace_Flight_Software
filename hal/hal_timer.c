#include "hal_timer.h"
#include "pico/stdlib.h"
#include "hardware/timer.h"
#include "hardware/watchdog.h"

void hal_timer_init(void) {
    // Pico SDK timer is initialized automatically, nothing needed here.
}

uint32_t hal_timer_get_ms(void) {
    return to_ms_since_boot(get_absolute_time());
}

uint64_t hal_timer_get_us(void) {
    return to_us_since_boot(get_absolute_time());
}

void hal_timer_delay_ms(uint32_t ms) {
    while (ms > 50) {
        sleep_ms(50);
        watchdog_update();
        ms -= 50;
    }
    if (ms > 0) {
        sleep_ms(ms);
        watchdog_update();
    }
}

void hal_timer_delay_us(uint64_t us) {
    sleep_us(us);
}

