#include "hal_i2c.h"
#include "config/board_config.h"
#include "pico/stdlib.h"
#include "hardware/i2c.h"

void hal_i2c_init(void) {
    // Initialize standard I2C0 instance at configured baud rate
    i2c_init(SENSORS_I2C_INST, I2C_BAUDRATE);
    
    // Configure GP4 and GP5 pins for I2C function
    gpio_set_function(PIN_I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(PIN_I2C_SCL, GPIO_FUNC_I2C);
    
    // Enable pull-ups on SDA and SCL lines
    gpio_pull_up(PIN_I2C_SDA);
    gpio_pull_up(PIN_I2C_SCL);
}

int hal_i2c_write(uint8_t addr, const uint8_t *src, size_t len) {
    // Perform standard I2C write block with 20000us (20ms) timeout
    int result = i2c_write_timeout_us(SENSORS_I2C_INST, addr, src, len, false, 20000);
    return (result >= 0) ? 0 : result;
}

int hal_i2c_read(uint8_t addr, uint8_t *dst, size_t len) {
    // Perform standard I2C read block with 20000us (20ms) timeout
    int result = i2c_read_timeout_us(SENSORS_I2C_INST, addr, dst, len, false, 20000);
    return (result >= 0) ? 0 : result;
}

int hal_i2c_write_reg(uint8_t addr, uint8_t reg, const uint8_t *src, size_t len) {
    // Format write packet with register address prefix
    uint8_t buffer[len + 1];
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
        return result;
    }
    return hal_i2c_read(addr, dst, len);
}
