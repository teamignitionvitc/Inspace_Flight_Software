#include "recovery.h"
#include "hal_gpio.h"
#include "hal_timer.h"

// Example pin configurations, normally these belong in config/board_config.h
#define DROGUE_FIRE_PIN 14
#define MAIN_FIRE_PIN   15
#define DROGUE_SENSE_PIN 16
#define MAIN_SENSE_PIN   17

void recovery_init(void) {
    // Ensure fire pins are pulled low (safe) on initialization
    hal_gpio_init_pin(DROGUE_FIRE_PIN, HAL_GPIO_DIR_OUT, HAL_GPIO_PULL_DOWN);
    hal_gpio_init_pin(MAIN_FIRE_PIN, HAL_GPIO_DIR_OUT, HAL_GPIO_PULL_DOWN);
    
    hal_gpio_init_pin(DROGUE_SENSE_PIN, HAL_GPIO_DIR_IN, HAL_GPIO_PULL_DOWN);
    hal_gpio_init_pin(MAIN_SENSE_PIN, HAL_GPIO_DIR_IN, HAL_GPIO_PULL_DOWN);

    hal_gpio_write(DROGUE_FIRE_PIN, false);
    hal_gpio_write(MAIN_FIRE_PIN, false);
}

void recovery_fire_drogue(void) {
    // Note: Production logic would normally schedule a timer to hold this high for 1-2s
    hal_gpio_write(DROGUE_FIRE_PIN, true);
}

void recovery_fire_main(void) {
    hal_gpio_write(MAIN_FIRE_PIN, true);
}

bool recovery_check_drogue_continuity(void) {
    return hal_gpio_read(DROGUE_SENSE_PIN);
}

bool recovery_check_main_continuity(void) {
    return hal_gpio_read(MAIN_SENSE_PIN);
}