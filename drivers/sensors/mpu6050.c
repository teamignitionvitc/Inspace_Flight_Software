#include "mpu6050.h"
#include "hal/hal_i2c.h"
#include "hal/hal_timer.h"
#include "config/board_config.h"

// MPU6050 Registers
#define REG_SMPLRT_DIV   0x19
#define REG_CONFIG       0x1A
#define REG_GYRO_CONFIG  0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_XOUT_H 0x3B
#define REG_PWR_MGMT_1   0x6B
#define REG_WHO_AM_I     0x75

// Expected WHO_AM_I value
#define WHO_AM_I_VAL     0x68

bool mpu6050_init(void) {
    uint8_t id = 0;
    
    // 1. Verify WHO_AM_I (returns 0x68 regardless of AD0 pin state)
    if (hal_i2c_read_reg(ADDR_MPU6050, REG_WHO_AM_I, &id, 1) != 0 || id != WHO_AM_I_VAL) {
        return false;
    }
    
    // 2. Wake up MPU6050 (write 0x00 to PWR_MGMT_1)
    uint8_t pwr = 0x00;
    hal_i2c_write_reg(ADDR_MPU6050, REG_PWR_MGMT_1, &pwr, 1);
    hal_timer_delay_ms(50);
    
    // 3. Set Sample Rate Divider to 0 (1 kHz sampling rate)
    uint8_t smplrt = 0x00;
    hal_i2c_write_reg(ADDR_MPU6050, REG_SMPLRT_DIV, &smplrt, 1);
    
    // 4. Configure Low Pass Filter (DLPF_CFG = 2: 94 Hz accel bandwidth, 98 Hz gyro bandwidth)
    uint8_t cfg = 0x02;
    hal_i2c_write_reg(ADDR_MPU6050, REG_CONFIG, &cfg, 1);
    
    // 5. Set Gyro Range to +/- 500 deg/s (FS_SEL = 1, write 0x08)
    uint8_t gyro_cfg = 0x08;
    hal_i2c_write_reg(ADDR_MPU6050, REG_GYRO_CONFIG, &gyro_cfg, 1);
    
    // 6. Set Accel Range to +/- 8g (AFS_SEL = 2, write 0x10)
    uint8_t accel_cfg = 0x10;
    hal_i2c_write_reg(ADDR_MPU6050, REG_ACCEL_CONFIG, &accel_cfg, 1);
    
    return true;
}

bool mpu6050_read(mpu6050_data_t *data) {
    uint8_t raw[14];
    
    // Burst read 14 bytes starting from ACCEL_XOUT_H
    if (hal_i2c_read_reg(ADDR_MPU6050, REG_ACCEL_XOUT_H, raw, 14) != 0) {
        return false;
    }
    
    int16_t raw_ax = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t raw_ay = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t raw_az = (int16_t)((raw[4] << 8) | raw[5]);
    int16_t raw_temp = (int16_t)((raw[6] << 8) | raw[7]);
    int16_t raw_gx = (int16_t)((raw[8] << 8) | raw[9]);
    int16_t raw_gy = (int16_t)((raw[10] << 8) | raw[11]);
    int16_t raw_gz = (int16_t)((raw[12] << 8) | raw[13]);
    
    // Conversion factors:
    // Accel range +/- 8g -> sensitivity = 4096 LSB/g
    data->accel_x = (float)raw_ax / 4096.0f;
    data->accel_y = (float)raw_ay / 4096.0f;
    data->accel_z = (float)raw_az / 4096.0f;
    
    // Gyro range +/- 500 deg/s -> sensitivity = 65.5 LSB/deg/s
    data->gyro_x = (float)raw_gx / 65.5f;
    data->gyro_y = (float)raw_gy / 65.5f;
    data->gyro_z = (float)raw_gz / 65.5f;
    
    // Temperature: T = (raw / 340.0) + 36.53
    data->temp = ((float)raw_temp / 340.0f) + 36.53f;
    
    return true;
}
