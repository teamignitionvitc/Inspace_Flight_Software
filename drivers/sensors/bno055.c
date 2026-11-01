#include "bno055.h"
#include "hal/hal_i2c.h"
#include "hal/hal_timer.h"
#include "config/board_config.h"
#include <stdio.h>

// BNO055 Registers
#define REG_CHIP_ID          0x00
#define REG_EUL_DATA_X_LSB   0x1A // Heading
#define REG_QUA_DATA_W_LSB   0x20
#define REG_LIA_DATA_X_LSB   0x28 // Linear acceleration (no gravity)
#define REG_GYR_DATA_X_LSB   0x14
#define REG_OPR_MODE         0x3D
#define REG_PWR_MODE         0x3E
#define REG_SYS_TRIGGER      0x3F
#define REG_UNIT_SEL         0x3B

// BNO055 Modes
#define MODE_CONFIG          0x00
#define MODE_NDOF            0x0C

static uint8_t bno055_addr = 0x28; // Detected I2C address

bool bno055_init(void) {
    uint8_t chip_id = 0;
    
    // Try primary address 0x28 first
    bno055_addr = 0x28;
    if (hal_i2c_read_reg(bno055_addr, REG_CHIP_ID, &chip_id, 1) != 0 || chip_id != 0xA0) {
        // Fall back to alternative address 0x29
        bno055_addr = 0x29;
        if (hal_i2c_read_reg(bno055_addr, REG_CHIP_ID, &chip_id, 1) != 0 || chip_id != 0xA0) {
            printf("[BNO055] Device not found at 0x28 or 0x29 (ID: 0x%02X)\n", chip_id);
            return false;
        }
    }
    
    // 1. Ensure Page 0 is selected
    uint8_t page_zero = 0x00;
    hal_i2c_write_reg(bno055_addr, 0x07, &page_zero, 1);
    hal_timer_delay_ms(10);

    // 2. Set to CONFIG mode
    uint8_t mode = MODE_CONFIG;
    hal_i2c_write_reg(bno055_addr, REG_OPR_MODE, &mode, 1);
    hal_timer_delay_ms(30);
    
    // 3. Reset the sensor
    uint8_t reset_val = 0x20; // SYS_TRIGGER bit 5 reset
    hal_i2c_write_reg(bno055_addr, REG_SYS_TRIGGER, &reset_val, 1);
    hal_timer_delay_ms(50);
    
    // 4. Poll until sensor finishes power-on self-test and reports Chip ID 0xA0 (up to 1000ms)
    bool booted = false;
    for (int retry = 0; retry < 30; retry++) {
        hal_timer_delay_ms(30);
        chip_id = 0;
        if (hal_i2c_read_reg(bno055_addr, REG_CHIP_ID, &chip_id, 1) == 0 && chip_id == 0xA0) {
            booted = true;
            break;
        }
    }
    if (!booted) {
        printf("[BNO055] Boot timeout after reset (ID: 0x%02X)\n", chip_id);
        return false;
    }
    
    // 5. Select Normal Power Mode and Page 0
    uint8_t pwr_mode = 0x00;
    hal_i2c_write_reg(bno055_addr, REG_PWR_MODE, &pwr_mode, 1);
    hal_timer_delay_ms(20);
    hal_i2c_write_reg(bno055_addr, 0x07, &page_zero, 1);
    hal_timer_delay_ms(10);
    
    // 6. Select Units (m/s^2, degrees, deg/s, Euler format)
    uint8_t units = 0x00;
    hal_i2c_write_reg(bno055_addr, REG_UNIT_SEL, &units, 1);
    hal_timer_delay_ms(20);
    
    // 7. Set to NDOF (9-DOF Sensor Fusion Mode)
    mode = MODE_NDOF;
    hal_i2c_write_reg(bno055_addr, REG_OPR_MODE, &mode, 1);
    hal_timer_delay_ms(100); // Allow sensor fusion engine to stabilize
    
    printf("[BNO055] Initialized successfully at 0x%02X\n", bno055_addr);
    return true;
}

bool bno055_read(bno055_data_t *data) {
    if (!data) return false;

    // Burst read 26 contiguous bytes from 0x14 to 0x2D:
    // 0x14..0x19: Gyro X, Y, Z (6 bytes)
    // 0x1A..0x1F: Euler Heading, Roll, Pitch (6 bytes)
    // 0x20..0x27: Quaternion W, X, Y, Z (8 bytes)
    // 0x28..0x2D: Linear Accel X, Y, Z (6 bytes)
    uint8_t buf[26];
    if (hal_i2c_read_reg(bno055_addr, REG_GYR_DATA_X_LSB, buf, 26) != 0) {
        return false;
    }
    
    // Gyro (0x14..0x19)
    int16_t raw_gyro_x = (int16_t)(buf[0] | (buf[1] << 8));
    int16_t raw_gyro_y = (int16_t)(buf[2] | (buf[3] << 8));
    int16_t raw_gyro_z = (int16_t)(buf[4] | (buf[5] << 8));
    
    // Euler (0x1A..0x1F)
    int16_t raw_yaw   = (int16_t)(buf[6]  | (buf[7] << 8));
    int16_t raw_roll  = (int16_t)(buf[8]  | (buf[9] << 8));
    int16_t raw_pitch = (int16_t)(buf[10] | (buf[11] << 8));
    
    // Quaternions (0x20..0x27)
    int16_t raw_qw = (int16_t)(buf[12] | (buf[13] << 8));
    int16_t raw_qx = (int16_t)(buf[14] | (buf[15] << 8));
    int16_t raw_qy = (int16_t)(buf[16] | (buf[17] << 8));
    int16_t raw_qz = (int16_t)(buf[18] | (buf[19] << 8));
    
    // Linear Acceleration (0x28..0x2D)
    int16_t raw_ax = (int16_t)(buf[20] | (buf[21] << 8));
    int16_t raw_ay = (int16_t)(buf[22] | (buf[23] << 8));
    int16_t raw_az = (int16_t)(buf[24] | (buf[25] << 8));
    
    // Scale values:
    data->gyro_x = (float)raw_gyro_x / 16.0f;
    data->gyro_y = (float)raw_gyro_y / 16.0f;
    data->gyro_z = (float)raw_gyro_z / 16.0f;
    
    data->yaw   = (float)raw_yaw / 16.0f;
    data->roll  = (float)raw_roll / 16.0f;
    data->pitch = (float)raw_pitch / 16.0f;
    
    data->q_w = (float)raw_qw / 16384.0f;
    data->q_x = (float)raw_qx / 16384.0f;
    data->q_y = (float)raw_qy / 16384.0f;
    data->q_z = (float)raw_qz / 16384.0f;
    
    data->accel_x = (float)raw_ax / 100.0f;
    data->accel_y = (float)raw_ay / 100.0f;
    data->accel_z = (float)raw_az / 100.0f;
    
    return true;
}
