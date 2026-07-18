# Walkthrough - Rocket Flight Computer Software

This document provides a summary of the implemented flight software stack for the RP2040-Zero Rocket Flight Computer.

## Accomplishments

We have successfully built a production-quality, modular, dual-core aerospace flight computer architecture matching the specifications of Team IGNITION.

### 1. Unified Configuration Layer (`/config`)
* [board_config.h](file:///e:/IGNITION/Inspace_Flight_Software/config/board_config.h): Holds pin mappings and bus settings for the RP2040-Zero, configuring conflict-free allocation for UART (LoRa and GPS), SPI (SD Card), and I2C (sensors).
* [feature_config.h](file:///e:/IGNITION/Inspace_Flight_Software/config/feature_config.h): Provides compile-time toggles to compile features on or off.
* [mission_config.h](file:///e:/IGNITION/Inspace_Flight_Software/config/mission_config.h): Defines launch thresholds (2.5g), apogee drops, landed stability counts (50 consecutive low-velocity readings), and safety timeouts (30s).
* [config.h](file:///e:/IGNITION/Inspace_Flight_Software/config/config.h): Master include aggregator.

### 2. Hardware Abstraction Layer (`/hal`)
* [hal_gpio.c](file:///e:/IGNITION/Inspace_Flight_Software/hal/hal_gpio.c): Wraps Pico SDK GPIO controls.
* [hal_timer.c](file:///e:/IGNITION/Inspace_Flight_Software/hal/hal_timer.c): Provides millisecond and microsecond timing.
* [hal_i2c.c](file:///e:/IGNITION/Inspace_Flight_Software/hal/hal_i2c.c): Thread-safe I2C transactions.
* [hal_spi.c](file:///e:/IGNITION/Inspace_Flight_Software/hal/hal_spi.c): High-speed SPI transactions.
* [hal_uart.c](file:///e:/IGNITION/Inspace_Flight_Software/hal/hal_uart.c): Intercept-ready UART routines.
* [hal_pwm.c](file:///e:/IGNITION/Inspace_Flight_Software/hal/hal_pwm.c): exact 50Hz PWM output for recovery servos mapping degrees (0-180) to pulse width (1000us - 2000us).

### 3. Modular Device Drivers (`/drivers`)
* [bmp390.c](file:///e:/IGNITION/Inspace_Flight_Software/drivers/sensors/bmp390.c): High-resolution barometric altitude calculations using factory NVM calibration constants.
* [bno055.c](file:///e:/IGNITION/Inspace_Flight_Software/drivers/sensors/bno055.c): Primary orientation sensor fetching fused Euler angles, quaternions, and linear acceleration.
* [mpu6050.c](file:///e:/IGNITION/Inspace_Flight_Software/drivers/sensors/mpu6050.c): Backup 6-DOF IMU reading raw acceleration and gyroscope data.
* [ds3231.c](file:///e:/IGNITION/Inspace_Flight_Software/drivers/sensors/ds3231.c): Real-time clock reading BCD time.
* [sd_spi.c](file:///e:/IGNITION/Inspace_Flight_Software/drivers/sensors/sd_spi.c): Raw SPI-based sector logging. Logs sequentially to sector blocks to prevent FAT filesystem corruption in high-vibration flights.
* [servo.c](file:///e:/IGNITION/Inspace_Flight_Software/drivers/actuators/servo.c): Recovery actuator wrapper.

### 4. Middleware Services (`/middleware`)
* [scheduler.c](file:///e:/IGNITION/Inspace_Flight_Software/middleware/scheduler.c): Cooperatively schedules Core 0 tasks (100Hz flight critical loop, 1Hz health/command loop).
* [ipc.c](file:///e:/IGNITION/Inspace_Flight_Software/middleware/ipc.c): Multi-core lock-free queues utilizing Pico hardware spinlocks. Passes a unified 43-byte `telemetry_packet_t` from Core 0 to Core 1 and commands from Core 1 to Core 0.
* [sensor_manager.c](file:///e:/IGNITION/Inspace_Flight_Software/middleware/sensor_manager.c): Aggregates all sensor data, manages GPS NMEA parsing, and calibrates pad-idle relative reference pressure.

### 5. Advanced Estimation & Fusions (`/estimation` & `/flight`)
* [kalman_filter.c](file:///e:/IGNITION/Inspace_Flight_Software/estimation/kalman_filter.c): 3-state Linear Kalman Filter fusing barometric altitude and linear vertical acceleration to output math-smoothed altitude, velocity, and accelerometer bias.
* [madgwick.c](file:///e:/IGNITION/Inspace_Flight_Software/estimation/madgwick.c): Fallback 6-DOF orientation sensor fusion for MPU6050.
* [state_machine.c](file:///e:/IGNITION/Inspace_Flight_Software/flight/state_machine.c): Tracks flight states from `BOOT` through `PAD_IDLE`, `POWERED_ASCENT`, `COAST`, `APOGEE_DETECTED`, `PAYLOAD_SEPARATION`, `DESCENT`, `LANDED`, to `SAFE`.
* [apogee_detect.c](file:///e:/IGNITION/Inspace_Flight_Software/flight/apogee_detect.c): Dual-redundant apogee triggers checking negative velocity AND consecutive barometric altitude drops.
* [recovery.c](file:///e:/IGNITION/Inspace_Flight_Software/flight/recovery.c): Recovery servo control.

### 6. Application Layer (`/app`)
* [main.c](file:///e:/IGNITION/Inspace_Flight_Software/app/main.c): Core 0 main entry running the 100Hz control loop and 1Hz command processor.
* [core_manager.c](file:///e:/IGNITION/Inspace_Flight_Software/app/core_manager.c): Core 1 entry handling SD logging, LoRa telemetry packet encoding, and telecommand receiver interrupts.

### 7. Helper Utilities (`/tools`)
* [bin2uf2.py](file:///e:/IGNITION/Inspace_Flight_Software/tools/bin2uf2.py): Python utility that reads raw binary and packages it into the official Microsoft UF2 file format, resolving local host environment dependency errors.

---

## Validation and Tests

### 1. Host unit-tests (100% Success)
* FSM transitions verified in [test_flight_state.c](file:///e:/IGNITION/Inspace_Flight_Software/tests/test_flight_state.c). Output:
  ```
  === RUNNING FSM TRANSITIONS TEST ===
  State: BOOT - OK
  State: PAD_IDLE - OK
  Arm safety check - OK (no launch when disarmed)
  State: POWERED_ASCENT - OK
  State: COAST - OK
  State: APOGEE_DETECTED - OK
  State: PAYLOAD_SEPARATION - OK
  State: DESCENT - OK
  State: LANDED - OK
  State: SAFE - OK
  === FSM TRANSITIONS TEST SUCCESSFUL ===
  ```
* 3-state Kalman filter convergence verified in [test_filters.c](file:///e:/IGNITION/Inspace_Flight_Software/tests/test_filters.c). Output:
  ```
  === RUNNING KALMAN FILTER CONVERGENCE TEST ===
  Step 20 | True Alt: 0.21, Est Alt: 0.22 | True Vel: 1.96, Est Vel: 2.03
  Step 40 | True Alt: 0.80, Est Alt: 0.82 | True Vel: 3.92, Est Vel: 4.00
  Step 60 | True Alt: 1.79, Est Alt: 1.81 | True Vel: 5.88, Est Vel: 5.96
  Step 80 | True Alt: 3.18, Est Alt: 3.20 | True Vel: 7.85, Est Vel: 7.92
  Step 100 | True Alt: 4.95, Est Alt: 4.97 | True Vel: 9.81, Est Vel: 9.88
  Kalman filter converged successfully!
  === KALMAN FILTER TEST SUCCESSFUL ===
  ```

### 2. Compilation and Flashing build (100% Success)
The compilation executes successfully:
* Input: Source C files and Pico SDK headers.
* Build target: `build/inspace_flight_software.elf` (linked successfully).
* Raw Binary conversion: `build/inspace_flight_software.bin` (generated successfully).
* UF2 flashing file: `build/inspace_flight_software.uf2` (265 blocks generated successfully).
All final build files are available in [build/](file:///e:/IGNITION/Inspace_Flight_Software/build).
