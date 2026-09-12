#ifndef FEATURE_CONFIG_H
#define FEATURE_CONFIG_H

// Feature toggles for compilation flexibility
#define ENABLE_LORA             1 // Enabled
#define ENABLE_GPS              0 // Disabled
#define ENABLE_SD_LOGGING       0 // Disabled
#define ENABLE_KALMAN           0 // Disabled
#define SENSOR_FAIL_THRESHOLD 100 // Number of consecutive failures before reset
#define MAX_I2C_RESET_ATTEMPTS 3 // Max bus reset attempts before safe mode
#define ENABLE_RTC              1 // Enabled
#define ENABLE_ACTIVE_FINS      0 // Disabled
#define ENABLE_USB_DEBUG        1 // Enabled

#endif // FEATURE_CONFIG_H