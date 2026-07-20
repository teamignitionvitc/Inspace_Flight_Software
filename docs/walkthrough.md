# Walkthrough - Rocket Flight Computer Software

This document provides a summary of the implemented flight software stack and recent hardware/telemetry updates.

## Recent Integration Achievements

### 1. Swapped I2C and UART0 Pins Mapping
* **Problem**: The I2C sensors (BNO055 + BME280) were physically wired to GP4 and GP5, but configured in code to GP0 and GP1. The LoRa UART radio was physically wired to GP0 and GP1, but configured to GP4 and GP5. This conflict caused I2C communication failures and kept the sensors silent.
* **Resolution**: Modified [config/board_config.h](file:///e:/IGNITION/Inspace_Flight_Software/config/board_config.h) to swap these pins:
  * `PIN_I2C_SDA` = `4`, `PIN_I2C_SCL` = `5` (GP4/GP5)
  * `PIN_LORA_TX` = `0`, `PIN_LORA_RX` = `1` (GP0/GP1)

### 2. ESP32-C3 Ground Station Code
* **Sketch**: Created [docs/esp32_c3_ground_station/esp32_c3_ground_station.ino](file:///e:/IGNITION/Inspace_Flight_Software/docs/esp32_c3_ground_station/esp32_c3_ground_station.ino) for the ground station receiver.
* **Stream parsing**: Decodes 43-byte binary packets from the E32 radio using a circular-buffer XOR checksum parser, outputs raw ASCII event streams directly, and provides a keyboard telecommand uplink interface.

### 3. Enabled LoRa Transceiver Commands
* **Configuration**: Set `ENABLE_LORA` to `1` in [config/feature_config.h](file:///e:/IGNITION/Inspace_Flight_Software/config/feature_config.h).
* **Command Map**: Added `p` (Ping) command mapping to Core 1 command receivers in [app/core_manager.c](file:///e:/IGNITION/Inspace_Flight_Software/app/core_manager.c).
* **Event Transmission**: Updated `telemetry_send_ascii_event` in [telemetry/telemetry.c](file:///e:/IGNITION/Inspace_Flight_Software/telemetry/telemetry.c) to broadcast `$S` messages over the radio link.

---

## Technical Features Overview

### 1. Unified Configuration Layer (`/config`)
* [board_config.h](file:///e:/IGNITION/Inspace_Flight_Software/config/board_config.h): Pin assignments, bus instances, and I2C address maps.
* [feature_config.h](file:///e:/IGNITION/Inspace_Flight_Software/config/feature_config.h): Compile-time toggles (LoRa, Kalman, active TVC, and USB debug).
* [mission_config.h](file:///e:/IGNITION/Inspace_Flight_Software/config/mission_config.h): Flight FSM trigger constants (G-forces, altitude floors, stability counts).

### 2. Hardware Abstraction Layer (`/hal`)
* Wraps Pico SDK GPIO, Timer, I2C, SPI, UART, and PWM.
* [hal_pwm.c](file:///e:/IGNITION/Inspace_Flight_Software/hal/hal_pwm.c) outputs precise 50Hz signals to recovery servos mapping degrees to pulse widths.

### 3. Modular Device Drivers (`/drivers`)
* [bmp390.c](file:///e:/IGNITION/Inspace_Flight_Software/drivers/sensors/bmp390.c): Auto-detects BMP390, BMP280, and BME280 over the I2C bus and applies specific register mappings and factory calibration tables.
* [bno055.c](file:///e:/IGNITION/Inspace_Flight_Software/drivers/sensors/bno055.c): Probes primary orientations and linear accelerations.
* [rgb_led.c](file:///e:/IGNITION/Inspace_Flight_Software/drivers/actuators/rgb_led.c): Drives WS2812 status LED color codes using PIO.

### 4. Advanced Estimation & Fusions (`/estimation` & `/flight`)
* [kalman_filter.c](file:///e:/IGNITION/Inspace_Flight_Software/estimation/kalman_filter.c): Fuses barometric altitude and linear vertical acceleration to output altitude and velocity (incorporating our saved-state covariance update fixes).
* [state_machine.c](file:///e:/IGNITION/Inspace_Flight_Software/flight/state_machine.c): Controls state sequence updates and logs triggers to the console.

---

## Compilation Status
* Target: `build/inspace_flight_software.elf` (linked successfully).
* Raw Binary: `build/inspace_flight_software.bin` (generated successfully).
* UF2 Flashing File: `build/inspace_flight_software.uf2` (223 blocks generated successfully).
All final build files are available in [build/](file:///e:/IGNITION/Inspace_Flight_Software/build).
