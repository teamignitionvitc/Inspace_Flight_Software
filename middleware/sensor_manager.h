#ifndef SENSOR_MANAGER_H
#define SENSOR_MANAGER_H

#include <stdbool.h>
#include <stdint.h>
#include "config/feature_config.h"
#include "drivers/sensors/bmp390.h"
#include "drivers/sensors/bno055.h"
#include "drivers/sensors/mpu6050.h"
#include "drivers/sensors/ds3231.h"
#include "protocols/gps_nmea.h"

typedef struct {
    uint32_t timestamp_ms;
    
    // BMP390 Barometer
    bool bmp390_ok;
    bmp390_data_t bmp390;
    float alt_ground_ref; // Altitude at launch-pad
    
    // BNO055 Orientation (Primary IMU)
    bool bno055_ok;
    bno055_data_t bno055;
    
    // MPU6050 (Backup IMU)
    bool mpu6050_ok;
    mpu6050_data_t mpu6050;
    
    // DS3231 RTC
    bool ds3231_ok;
    ds3231_time_t rtc_time;
    
    // GPS
    bool gps_ok;
    gps_data_t gps;
    
    // Health and calibration flags
    uint8_t sensor_status_flags; // Bitfield of healthy sensors
} sensor_data_t;

bool sensor_manager_init(void);
bool sensor_manager_init_recovered(float restored_ground_ref);
void sensor_manager_update(sensor_data_t *data);
void sensor_manager_calibrate_altitude(void);
void sensor_manager_calibrate_all(void);
void sensor_manager_set_ground_ref(float ref);
float sensor_manager_get_ground_ref(void);
void sensor_manager_run_deferred_recovery(void); // Call from 1Hz health task only

bool sensor_manager_is_safe_mode(void);

#endif // SENSOR_MANAGER_H
