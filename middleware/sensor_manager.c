#include "sensor_manager.h"
#include "hal/hal_i2c.h"
#include "hal/hal_uart.h"
#include "hal/hal_timer.h"
#include "config/board_config.h"
#include "config/feature_config.h"
#include <stdio.h>
static void i2c_bus_reset(void) {
    // Recover and re‑initialize the I2C peripheral
    hal_i2c_recover_bus();
    hal_i2c_init();
    printf("[Sensor Manager] I2C bus reset performed\n");
}

#include <stdio.h>
#include <string.h>

static float initial_alt_sum = 0.0f;
static int initial_alt_samples = 0;
static float ground_alt_ref = 0.0f;
static gps_data_t gps_state;

bool sensor_manager_init(void) {
    // 1. Initialize I2C HAL
    hal_i2c_init();
    
    // 2. Initialize UART HAL (LoRa + GPS)
    hal_uart_init();
    
    // Initialize GPS parser state
    gps_nmea_init();
    memset(&gps_state, 0, sizeof(gps_data_t));
    
    bool all_ok = true;
    
    // 3. Initialize Sensors
    #if ENABLE_BACKUP_IMU
    if (!mpu6050_init()) {
        printf("[Sensor Manager] MPU6050 init FAILED\n");
        all_ok = false;
    } else {
        printf("[Sensor Manager] MPU6050 init OK\n");
    }
    #endif
    
    if (!bno055_init()) {
        printf("[Sensor Manager] BNO055 init FAILED\n");
        all_ok = false;
    } else {
        printf("[Sensor Manager] BNO055 init OK\n");
    }
    
    if (!bmp390_init()) {
        printf("[Sensor Manager] BMP390 init FAILED\n");
        all_ok = false;
    } else {
        printf("[Sensor Manager] BMP390 init OK\n");
    }
    
    #if ENABLE_RTC
    if (!ds3231_init()) {
        printf("[Sensor Manager] DS3231 init FAILED\n");
        all_ok = false;
    } else {
        printf("[Sensor Manager] DS3231 init OK\n");
    }
    #endif
    
    // Calibrate ground reference altitude on startup
    sensor_manager_calibrate_altitude();
    
    return all_ok;
}

void sensor_manager_calibrate_altitude(void) {
    printf("[Sensor Manager] Calibrating ground reference altitude...\n");
    initial_alt_sum = 0.0f;
    initial_alt_samples = 0;
    
    bmp390_data_t temp_bmp;
    // Collect 50 samples of barometric altitude
    for (int i = 0; i < 50; i++) {
        if (bmp390_read(&temp_bmp)) {
            initial_alt_sum += temp_bmp.altitude;
            initial_alt_samples++;
        }
        hal_timer_delay_ms(10);
    }
    
    if (initial_alt_samples > 0) {
        ground_alt_ref = initial_alt_sum / (float)initial_alt_samples;
        bmp390_set_reference_pressure(temp_bmp.pressure);
        printf("[Sensor Manager] Reference ground altitude set to: %.2f m\n", ground_alt_ref);
    } else {
        ground_alt_ref = 0.0f;
        printf("[Sensor Manager] WARNING: Ground altitude calibration failed, defaulting to 0.0m\n");
    }
}

static int bmp390_fail_count = 0;
static int bno055_fail_count = 0;
static int ds3231_fail_count = 0;

void sensor_manager_update(sensor_data_t *data) {
    data->timestamp_ms = hal_timer_get_ms();
    data->sensor_status_flags = 0;
    
    // 1. Read BMP390
    data->bmp390_ok = bmp390_read(&data->bmp390);
    if (data->bmp390_ok) {
        bmp390_fail_count = 0;
        // Compute relative altitude
        data->bmp390.altitude -= ground_alt_ref;
        data->alt_ground_ref = ground_alt_ref;
        data->sensor_status_flags |= (1 << 0);
    } else {
        bmp390_fail_count++;
        // If failed consecutively for 0.5s (50 samples at 100Hz), auto-reinitialize
        if (bmp390_fail_count >= 50) {
            printf("[Sensor Manager] BMP390 failed consecutively. Re-initializing...\n");
            bmp390_init();
            bmp390_fail_count = 0;
        }
    }
    
    // 2. Read BNO055
    data->bno055_ok = bno055_read(&data->bno055);
    if (data->bno055_ok) {
        bno055_fail_count = 0;
        data->sensor_status_flags |= (1 << 1);
    } else {
        bno055_fail_count++;
        // If failed consecutively for SENSOR_FAIL_THRESHOLD, reset I2C bus and re‑initialize
        if (bno055_fail_count >= SENSOR_FAIL_THRESHOLD) {
            printf("[Sensor Manager] BNO055 failed consecutively. Resetting I2C bus and re‑initializing...\n");
            i2c_bus_reset();
            bno055_init();
            bno055_fail_count = 0;
        }
    }
    
    // 3. Read MPU6050 (Backup IMU)
    #if ENABLE_BACKUP_IMU
    data->mpu6050_ok = mpu6050_read(&data->mpu6050);
    if (data->mpu6050_ok) {
        data->sensor_status_flags |= (1 << 2);
    }
    #else
    data->mpu6050_ok = false;
    #endif
    
    // 4. Read DS3231 RTC
    #if ENABLE_RTC
    data->ds3231_ok = ds3231_get_time(&data->rtc_time);
    if (data->ds3231_ok) {
        ds3231_fail_count = 0;
        data->sensor_status_flags |= (1 << 3);
    } else {
        ds3231_fail_count++;
        // If failed consecutively for SENSOR_FAIL_THRESHOLD, reset I2C bus and re‑initialize
        if (ds3231_fail_count >= SENSOR_FAIL_THRESHOLD) {
            printf("[Sensor Manager] DS3231 failed consecutively. Resetting I2C bus and re‑initializing...\n");
            i2c_bus_reset();
            ds3231_init();
            ds3231_fail_count = 0;
        }
    }
    #else
    data->ds3231_ok = false;
    #endif
    
    // 5. Poll GPS UART and update NMEA parser
    #if ENABLE_GPS
    while (hal_uart_has_data(GPS_UART_INST)) {
        char c = (char)hal_uart_read_char(GPS_UART_INST);
        if (gps_nmea_parse_char(c, &gps_state)) {
            // New valid GPS fix or GGA sentence parsed
        }
    }
    data->gps = gps_state;
    data->gps_ok = gps_state.fix;
    if (data->gps_ok) {
        data->sensor_status_flags |= (1 << 4);
    }
    #else
    data->gps_ok = false;
    #endif
}
