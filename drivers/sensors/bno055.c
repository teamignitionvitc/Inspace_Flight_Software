#include "bno055.h"
#include "hal/hal_i2c.h"
#include "hal/hal_timer.h"
#include "config/board_config.h"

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

bool bno055_init(void) {
    uint8_t chip_id = 0;
    
    // 1. Verify Chip ID (should be 0xA0)
    if (hal_i2c_read_reg(ADDR_BNO055, REG_CHIP_ID, &chip_id, 1) != 0 || chip_id != 0xA0) {
        return false;
    }
    
    // 2. Set to CONFIG mode
    uint8_t mode = MODE_CONFIG;
    hal_i2c_write_reg(ADDR_BNO055, REG_OPR_MODE, &mode, 1);
    hal_timer_delay_ms(20);
    
    // 3. Reset the sensor
    uint8_t reset_val = 0x20; // SYS_TRIGGER bit 5 reset
    hal_i2c_write_reg(ADDR_BNO055, REG_SYS_TRIGGER, &reset_val, 1);
    hal_timer_delay_ms(700); // Allow sensor time to boot up
    
    // 4. Verify connection again after reset
    if (hal_i2c_read_reg(ADDR_BNO055, REG_CHIP_ID, &chip_id, 1) != 0 || chip_id != 0xA0) {
        return false;
    }
    
    // 5. Select Units (m/s^2, degrees, deg/s, Euler format)
    uint8_t units = 0x00; // m/s^2, degrees, deg/s
    hal_i2c_write_reg(ADDR_BNO055, REG_UNIT_SEL, &units, 1);
    hal_timer_delay_ms(10);
    
    // 6. Set to NDOF (9-DOF Sensor Fusion Mode)
    mode = MODE_NDOF;
    hal_i2c_write_reg(ADDR_BNO055, REG_OPR_MODE, &mode, 1);
    hal_timer_delay_ms(80); // Wait for sensor fusion engine to stabilize
    
    return true;
}

bool bno055_read(bno055_data_t *data) {
    uint8_t buf[24];
    
    // Read Euler, Quaternion, Linear Accel, and Gyro data in a single burst read (starts from 0x14 through 0x2D)
    // 0x14 is GYR_DATA_X_LSB, 0x1A is EUL_DATA_X_LSB, 0x20 is QUA_DATA_W_LSB, 0x28 is LIA_DATA_X_LSB.
    // Rather than single burst of 26 bytes which might overflow I2C buffer, we can do targeted register reads:
    
    // Read Gyro (0x14 to 0x19) - 6 bytes
    if (hal_i2c_read_reg(ADDR_BNO055, REG_GYR_DATA_X_LSB, buf, 6) != 0) return false;
    int16_t raw_gyro_x = (int16_t)(buf[0] | (buf[1] << 8));
    int16_t raw_gyro_y = (int16_t)(buf[2] | (buf[3] << 8));
    int16_t raw_gyro_z = (int16_t)(buf[4] | (buf[5] << 8));
    
    // Read Euler (0x1A to 0x1F) - 6 bytes
    if (hal_i2c_read_reg(ADDR_BNO055, REG_EUL_DATA_X_LSB, buf, 6) != 0) return false;
    int16_t raw_yaw   = (int16_t)(buf[0] | (buf[1] << 8)); // Heading
    int16_t raw_roll  = (int16_t)(buf[2] | (buf[3] << 8));
    int16_t raw_pitch = (int16_t)(buf[4] | (buf[5] << 8));
    
    // Read Quaternions (0x20 to 0x27) - 8 bytes
    if (hal_i2c_read_reg(ADDR_BNO055, REG_QUA_DATA_W_LSB, buf, 8) != 0) return false;
    int16_t raw_qw = (int16_t)(buf[0] | (buf[1] << 8));
    int16_t raw_qx = (int16_t)(buf[2] | (buf[3] << 8));
    int16_t raw_qy = (int16_t)(buf[4] | (buf[5] << 8));
    int16_t raw_qz = (int16_t)(buf[6] | (buf[7] << 8));
    
    // Read Linear Acceleration (0x28 to 0x2D) - 6 bytes
    if (hal_i2c_read_reg(ADDR_BNO055, REG_LIA_DATA_X_LSB, buf, 6) != 0) return false;
    int16_t raw_ax = (int16_t)(buf[0] | (buf[1] << 8));
    int16_t raw_ay = (int16_t)(buf[2] | (buf[3] << 8));
    int16_t raw_az = (int16_t)(buf[4] | (buf[5] << 8));
    
    // Scale values:
    // Gyroscope: 1 LSB = 1/16 deg/s
    data->gyro_x = (float)raw_gyro_x / 16.0f;
    data->gyro_y = (float)raw_gyro_y / 16.0f;
    data->gyro_z = (float)raw_gyro_z / 16.0f;
    
    // Euler angles: 1 LSB = 1/16 degree
    data->yaw   = (float)raw_yaw / 16.0f;
    data->roll  = (float)raw_roll / 16.0f;
    data->pitch = (float)raw_pitch / 16.0f;
    
    // Quaternions: 1 LSB = 1/16384
    data->q_w = (float)raw_qw / 16384.0f;
    data->q_x = (float)raw_qx / 16384.0f;
    data->q_y = (float)raw_qy / 16384.0f;
    data->q_z = (float)raw_qz / 16384.0f;
    
    // Linear acceleration: 1 LSB = 1 mm/s^2 = 0.001 m/s^2 (or 100 LSB = 1 m/s^2)
    // Actually, BNO055 default config scales linear accel units such that 1 LSB = 1 cm/s^2 = 0.01 m/s^2.
    // Let's divide by 100.0f to get m/s^2.
    data->accel_x = (float)raw_ax / 100.0f;
    data->accel_y = (float)raw_ay / 100.0f;
    data->accel_z = (float)raw_az / 100.0f;
    
    return true;
}
