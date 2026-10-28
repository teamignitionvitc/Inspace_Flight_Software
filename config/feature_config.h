#ifndef FEATURE_CONFIG_H
#define FEATURE_CONFIG_H

// Feature toggles for compilation flexibility
#define ENABLE_LORA             1 // Enabled
#define ENABLE_GPS              0 // Disabled
#define ENABLE_SD_LOGGING       1 // Enabled (Data logging)
#define ENABLE_STATE_RECOVERY   1 // Enabled (Flash state persistence across power reset)
#define ENABLE_KALMAN           0 // Disabled
#define ENABLE_BACKUP_IMU       0 // Disabled
#define ENABLE_RTC              1 // Enabled
#define ENABLE_ACTIVE_FINS      0 // Disabled
#define ENABLE_BUZZER           1 // Enabled (Acoustic state signaling & locator on GP14)
#define ENABLE_USB_DEBUG        1 // Enabled

// Sensor recovery limits
#ifndef SENSOR_FAIL_THRESHOLD
#define SENSOR_FAIL_THRESHOLD   100
#endif

#ifndef MAX_I2C_RESET_ATTEMPTS
#define MAX_I2C_RESET_ATTEMPTS  3
#endif

#endif // FEATURE_CONFIG_H