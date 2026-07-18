# Tasks

- `[x]` Environment setup (install ARM GCC, clone Pico SDK, verify)
- `[x]` Configuration files (`board_config.h`, `feature_config.h`, `mission_config.h`, `config.h`)
- `[x]` Hardware Abstraction Layer (`hal_gpio`, `hal_timer`, `hal_i2c`, `hal_spi`, `hal_uart`, `hal_pwm`)
- `[x]` Sensors and Actuator Drivers (`bmp390`, `bno055`, `mpu6050`, `ds3231`, `gps`, `sd_spi`, `servo`)
- `[x]` Middleware and Services (`scheduler`, `ipc`, `sensor_manager`)
- `[x]` State Estimation (`kalman_filter`, `madgwick`)
- `[x]` Flight Logic (`state_machine`, `apogee_detect`, `recovery`)
- `[x]` Telemetry, Protocols, and Logger (`telemetry`, `gps_nmea`, `logger`)
- `[x]` Application (`main.c`, `core_manager`)
- `[x]` Build configuration (`CMakeLists.txt`, `pico_sdk_import.cmake`)
- `[x]` Testing and Verification (Host unit tests, compilation validation)
