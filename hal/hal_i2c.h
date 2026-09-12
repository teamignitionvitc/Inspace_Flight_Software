#ifndef HAL_I2C_H
#define HAL_I2C_H

#include <stdint.h>
#include <stddef.h>

void hal_i2c_init(void);
void hal_i2c_deinit(void);
int hal_i2c_write(uint8_t addr, const uint8_t *src, size_t len);
int hal_i2c_read(uint8_t addr, uint8_t *dst, size_t len);
int hal_i2c_write_reg(uint8_t addr, uint8_t reg, const uint8_t *src, size_t len);
int hal_i2c_read_reg(uint8_t addr, uint8_t reg, uint8_t *dst, size_t len);

void hal_i2c_recover_bus(void);

#endif // HAL_I2C_H
