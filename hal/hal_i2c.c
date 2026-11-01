#include "hal_i2c.h"
#include "config/board_config.h"
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include <stdio.h>

void hal_i2c_recover_bus(void) {
    // 1. Initialize pins as GPIO inputs with pull-ups enabled
    gpio_init(PIN_I2C_SDA);
    gpio_init(PIN_I2C_SCL);
    gpio_pull_up(PIN_I2C_SDA);
    gpio_pull_up(PIN_I2C_SCL);
    gpio_set_dir(PIN_I2C_SDA, GPIO_IN);
    gpio_set_dir(PIN_I2C_SCL, GPIO_IN);
    sleep_us(100);
    
    // 2. If both lines are already HIGH, the bus is idle and healthy — DO NOT TOUCH OR GLITCH THE BUS!
    if (gpio_get(PIN_I2C_SDA) == 1 && gpio_get(PIN_I2C_SCL) == 1) {
        return;
    }
    
    // 3. SDA or SCL is stuck LOW: print recovery message and clock out stuck slave
    printf("[I2C Recovery] Bus stuck detected (SDA=%d, SCL=%d). Clocking SCL to clear slave...\n",
           gpio_get(PIN_I2C_SDA), gpio_get(PIN_I2C_SCL));
    
    gpio_set_dir(PIN_I2C_SCL, GPIO_OUT);
    for (int i = 0; i < 16; i++) {
        gpio_put(PIN_I2C_SCL, 0);
        sleep_us(10);
        gpio_put(PIN_I2C_SCL, 1);
        sleep_us(10);
        if (gpio_get(PIN_I2C_SDA) == 1) {
            printf("[I2C Recovery] SDA released HIGH after %d clock pulses.\n", i + 1);
            break;
        }
    }
    
    // 4. Generate clean STOP condition:
    // Pull SCL LOW, pull SDA LOW, release SCL HIGH, release SDA HIGH
    gpio_put(PIN_I2C_SCL, 0);
    sleep_us(10);
    gpio_set_dir(PIN_I2C_SDA, GPIO_OUT);
    gpio_put(PIN_I2C_SDA, 0);
    sleep_us(10);
    gpio_set_dir(PIN_I2C_SCL, GPIO_IN); // Let pullup pull SCL high
    sleep_us(10);
    gpio_set_dir(PIN_I2C_SDA, GPIO_IN); // Let pullup pull SDA high (clean STOP)
    sleep_us(50);
}

void hal_i2c_init(void) {
    // Run bus recovery before initializing I2C controller
    hal_i2c_recover_bus();

    // Initialize standard I2C0 instance at configured baud rate
    i2c_init(SENSORS_I2C_INST, I2C_BAUDRATE);
    
    // Configure pins for I2C function
    gpio_set_function(PIN_I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(PIN_I2C_SCL, GPIO_FUNC_I2C);
    
    // Enable pull-ups on SDA and SCL lines
    gpio_pull_up(PIN_I2C_SDA);
    gpio_pull_up(PIN_I2C_SCL);
}

void hal_i2c_deinit(void) {
    i2c_deinit(SENSORS_I2C_INST);
}

int hal_i2c_write(uint8_t addr, const uint8_t *src, size_t len) {
    // Perform standard I2C write block with 20000us (20ms) timeout
    int result = i2c_write_timeout_us(SENSORS_I2C_INST, addr, src, len, false, 20000);
    if (result < 0) {
        SENSORS_I2C_INST->restart_on_next = false;
    }
    return (result >= 0) ? 0 : result;
}

int hal_i2c_read(uint8_t addr, uint8_t *dst, size_t len) {
    // Perform standard I2C read block with 20000us (20ms) timeout
    int result = i2c_read_timeout_us(SENSORS_I2C_INST, addr, dst, len, false, 20000);
    if (result < 0) {
        SENSORS_I2C_INST->restart_on_next = false;
    }
    return (result >= 0) ? 0 : result;
}

int hal_i2c_write_reg(uint8_t addr, uint8_t reg, const uint8_t *src, size_t len) {
    // Fixed-size buffer: reg byte + up to 31 data bytes
    #define HAL_I2C_MAX_WRITE_LEN 31
    if (len > HAL_I2C_MAX_WRITE_LEN) {
        return -1; // Reject oversized writes
    }
    uint8_t buffer[HAL_I2C_MAX_WRITE_LEN + 1];
    buffer[0] = reg;
    for (size_t i = 0; i < len; i++) {
        buffer[i + 1] = src[i];
    }
    return hal_i2c_write(addr, buffer, len + 1);
}

int hal_i2c_read_reg(uint8_t addr, uint8_t reg, uint8_t *dst, size_t len) {
    // Write register address first (no stop bit), then read payload with 20ms timeout
    int result = i2c_write_timeout_us(SENSORS_I2C_INST, addr, &reg, 1, true, 20000);
    if (result < 0) {
        SENSORS_I2C_INST->restart_on_next = false;
        return result;
    }
    return hal_i2c_read(addr, dst, len);
}
