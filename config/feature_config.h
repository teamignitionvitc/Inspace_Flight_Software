#ifndef FEATURE_CONFIG_H
#define FEATURE_CONFIG_H

// Feature toggles for compilation flexibility
#define ENABLE_LORA             1 // Enabled: LoRa telemetry radio is active
#define ENABLE_GPS              0 // Disabled: no GPS module connected
#define ENABLE_SD_LOGGING       0 // Disabled: no SD card module connected
#define ENABLE_KALMAN           1 // Enabled: Kalman fusion is active
#define ENABLE_BACKUP_IMU       0 // Disabled: no MPU6050 backup IMU connected
#define ENABLE_RTC              0 // Disabled: no DS3231 RTC connected
#define ENABLE_ACTIVE_FINS      0 // Disabled: TVC disabled by default
#define ENABLE_USB_DEBUG        1 // Enabled: output telemetry to USB Serial (115200 baud)

#endif // FEATURE_CONFIG_H