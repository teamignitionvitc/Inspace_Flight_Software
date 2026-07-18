#ifndef FEATURE_CONFIG_H
#define FEATURE_CONFIG_H

// Feature toggles for compilation flexibility
#define ENABLE_LORA             1
#define ENABLE_GPS              1
#define ENABLE_SD_LOGGING       1
#define ENABLE_KALMAN           1
#define ENABLE_BACKUP_IMU       1
#define ENABLE_ACTIVE_FINS      0 // TVC disabled by default for CanSat/Model Rocket simplicity
#define ENABLE_USB_DEBUG        1

#endif // FEATURE_CONFIG_H