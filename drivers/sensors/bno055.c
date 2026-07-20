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

static uint8_t bno055_addr = 0x28; // Detected I2C address

bool bno055_init(void) {
    uint8_t chip_id = 0;
    
    // Try primary address 0x28 first
    bno055_addr = 0x28;
    if (hal_i2c_read_reg(bno055_addr, REG_CHIP_ID, &chip_id, 1) != 0 || chip_id != 0xA0) {
        // Fall back to alternative address 0x29
        bno055_addr = 0x29;
        if (hal_i2c_read_reg(bno055_addr, REG_CHIP_ID, &chip_id, 1) != 0 || chip_id != 0xA0) {
            return false;
        }
    }
    
    // 2. Set to CONFIG mode
    uint8_t mode = MODE_CONFIG;
    hal_i2c_write_reg(bno055_addr, REG_OPR_MODE, &mode, 1);
    hal_timer_delay_ms(20);
    
    // 3. Reset the sensor
    uint8_t reset_val = 0x20; // SYS_TRIGGER bit 5 reset
    hal_i2c_write_reg(bno055_addr, REG_SYS_TRIGGER, &reset_val, 1);
    hal_timer_delay_ms(700); // Allow sensor time to boot up
    
    // 4. Verify connection again after reset
    if (hal_i2c_read_reg(bno055_addr, REG_CHIP_ID, &chip_id, 1) != 0 || chip_id != 0xA0) {
        return false;
    }
    
    // 5. Select Units (m/s^2, degrees, deg/s, Euler format)
    uint8_t units = 0x00; // m/s^2, degrees, deg/s
    hal_i2c_write_reg(bno055_addr, REG_UNIT_SEL, &units, 1);
    hal_timer_delay_ms(10);
    
    // 6. Set to NDOF (9-DOF Sensor Fusion Mode)
    mode = MODE_NDOF;
    hal_i2c_write_reg(bno055_addr, REG_OPR_MODE, &mode, 1);
    hal_timer_delay_ms(80); // Wait for sensor fusion engine to stabilize
    
    return true;
}

bool bno055_read(bno055_data_t *data) {
    uint8_t buf[24];
    
    // Read Gyro (0x14 to 0x19) - 6 bytes
    if (hal_i2c_read_reg(bno055_addr, REG_GYR_DATA_X_LSB, buf, 6) != 0) return false;
    int16_t raw_gyro_x = (int16_t)(buf[0] | (buf[1] << 8));
    int16_t raw_gyro_y = (int16_t)(buf[2] | (buf[3] << 8));
    int16_t raw_gyro_z = (int16_t)(buf[4] | (buf[5] << 8));
    
    // Read Euler (0x1A to 0x1F) - 6 bytes
    if (hal_i2c_read_reg(bno055_addr, REG_EUL_DATA_X_LSB, buf, 6) != 0) return false;
    int16_t raw_yaw   = (int16_t)(buf[0] | (buf[1] << 8));
    int16_t raw_roll  = (int16_t)(buf[2] | (buf[3] << 8));
    int16_t raw_pitch = (int16_t)(buf[4] | (buf[5] << 8));
    
    // Read Quaternions (0x20 to 0x27) - 8 bytes
    if (hal_i2c_read_reg(bno055_addr, REG_QUA_DATA_W_LSB, buf, 8) != 0) return false;
    int16_t raw_qw = (int16_t)(buf[0] | (buf[1] << 8));
    int16_t raw_qx = (int16_t)(buf[2] | (buf[3] << 8));
    int16_t raw_qy = (int16_t)(buf[4] | (buf[5] << 8));
    int16_t raw_qz = (int16_t)(buf[6] | (buf[7] << 8));
    
    // Read Linear Acceleration (0x28 to 0x2D) - 6 bytes
    if (hal_i2c_read_reg(bno055_addr, REG_LIA_DATA_X_LSB, buf, 6) != 0) return false;
    int16_t raw_ax = (int16_t)(buf[0] | (buf[1] << 8));
    int16_t raw_ay = (int16_t)(buf[2] | (buf[3] << 8));
    int16_t raw_az = (int16_t)(buf[4] | (buf[5] << 8));
    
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
