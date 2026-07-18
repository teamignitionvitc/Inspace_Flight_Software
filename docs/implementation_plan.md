# Implementation Plan - Rocket Flight Computer Software

This document describes the architectural design and implementation plan for the Rocket Flight Computer (FC) based on the RP2040-Zero microcontroller, utilizing the Raspberry Pi Pico SDK.

## System Architecture

The design follows a layered, modular aerospace software architecture to isolate hardware details, promote reusability, and enforce safety.

```mermaid
graph TD
    subgraph "Application Layer"
        main["main.c / core_manager"]
    end
    subgraph "Flight & Control Logic"
        fsm["state_machine"]
        apogee["apogee_detect"]
        recovery["recovery"]
        pid["pid / fin_controller"]
    end
    subgraph "State Estimation"
        kf["kalman_filter"]
        madgwick["madgwick / sensor_fusion"]
    end
    subgraph "Middleware & Services"
        scheduler["scheduler"]
        ipc["ipc (lock-free queues)"]
        sensor_mgr["sensor_manager"]
        logger["logger"]
        telemetry["telemetry"]
    end
    subgraph "HAL & Drivers"
        hal["HAL (GPIO, I2C, SPI, UART, PWM)"]
        drivers["Drivers (BMP390, BNO055, MPU6050, DS3231, GPS, SD Card, LoRa)"]
    end

    main --> scheduler
    scheduler --> fsm
    fsm --> apogee
    fsm --> recovery
    kf --> fsm
    madgwick --> fsm
    sensor_mgr --> kf
    sensor_mgr --> madgwick
    sensor_mgr --> drivers
    drivers --> hal
    ipc --> logger
    ipc --> telemetry
```

### Multicore Execution Strategy
* **Core 0 (Flight Critical)**:
  * Sensor acquisition (IMUs, Barometer) at 100 Hz.
  * Attitude estimation (Madgwick) and State estimation (Kalman).
  * Flight State Machine transitions & Event detection (Apogee, separation).
  * Actuator output (recovery servo, LED status).
  * Deterministic execution, non-blocking I/O.
* **Core 1 (Background & Comms)**:
  * Telemetry transmission (LoRa E32-433T20D & USB debug) at 10 Hz.
  * GPS NMEA parsing (UART interrupts / background processing).
  * Data logging to SD Card (SPI) using a non-blocking queue.
  * Ground commands parsing and execution.

---

## Hardware Configuration & Pin Mappings

The RP2040-Zero pin assignments are designed to avoid peripheral conflicts and maximize hardware capabilities:

| RP2040 Pin | Function | Hardware Peripheral | Connection / Notes |
|---|---|---|---|
| **GP0** | LoRa TX | UART0 TX | To E32-433T20D RX |
| **GP1** | LoRa RX | UART0 RX | From E32-433T20D TX |
| **GP2** | Actuator 2 / TVC Servo 1 | PWM Channel 1A | Optional Fin stabilization / Backup Pyro |
| **GP3** | Actuator 3 / TVC Servo 2 | PWM Channel 1B | Optional Fin stabilization / Backup Pyro |
| **GP4** | I2C SDA | I2C0 SDA | Shared: BNO055, MPU6050, BMP390, DS3231 |
| **GP5** | I2C SCL | I2C0 SCL | Shared: BNO055, MPU6050, BMP390, DS3231 |
| **GP8** | GPS TX | UART1 TX | To Quectel L89HA RX |
| **GP9** | GPS RX | UART1 RX | From Quectel L89HA TX |
| **GP10** | SD SCK | SPI1 SCK | To MicroSD SPI Clock |
| **GP11** | SD MOSI | SPI1 TX | To MicroSD SPI Data In |
| **GP12** | SD MISO | SPI1 RX | From MicroSD SPI Data Out |
| **GP13** | SD CS | GPIO | MicroSD Chip Select |
| **GP15** | Parachute Servo | PWM Channel 7B | Primary Parachute Release Servo |
| **GP16** | RGB LED | WS2812 PIO | RP2040-Zero Onboard WS2812 LED |

### I2C Address Map
* **BNO055**: `0x28` (or `0x29`)
* **MPU6050**: `0x69` (AD0 pulled high to avoid conflict with DS3231)
* **BMP390**: `0x77` (SDO pulled high)
* **DS3231 RTC**: `0x68`

---

## Proposed Changes (New Implementation Files)

All files listed below will be newly created in the repository.

### 1. Configuration Layer (`/config`)

#### [NEW] [board_config.h](file:///e:/IGNITION/Inspace_Flight_Software/config/board_config.h)
Defines pin numbers, I2C/SPI speeds, and hardware-specific constants.

#### [NEW] [feature_config.h](file:///e:/IGNITION/Inspace_Flight_Software/config/feature_config.h)
Provides compile-time configuration flags (e.g. `ENABLE_LORA`, `ENABLE_SD_LOGGING`, `ENABLE_GPS`, `ENABLE_KALMAN`).

#### [NEW] [mission_config.h](file:///e:/IGNITION/Inspace_Flight_Software/config/mission_config.h)
Defines mission-specific thresholds:
* Launch detection acceleration threshold (e.g. 2.5g for 3 consecutive readings).
* Apogee detection velocity count threshold.
* Safety timeouts (force deploy 30s after launch).
* Minimum deployment altitude (e.g., 30m) to prevent ground test misfires.
* Target servo angle for armed/deployed states.

#### [NEW] [config.h](file:///e:/IGNITION/Inspace_Flight_Software/config/config.h)
Master header file aggregating all configurations.

---

### 2. Hardware Abstraction Layer (`/hal`)

#### [NEW] [hal_gpio.c](file:///e:/IGNITION/Inspace_Flight_Software/hal/hal_gpio.c) / [hal_gpio.h](file:///e:/IGNITION/Inspace_Flight_Software/hal/hal_gpio.h)
Wraps standard GPIO calls (init, read, write, toggle, interrupts).

#### [NEW] [hal_timer.c](file:///e:/IGNITION/Inspace_Flight_Software/hal/hal_timer.c) / [hal_timer.h](file:///e:/IGNITION/Inspace_Flight_Software/hal/hal_timer.h)
Provides timing utilities: microsecond and millisecond counters, and busy delays.

#### [NEW] [hal_i2c.c](file:///e:/IGNITION/Inspace_Flight_Software/hal/hal_i2c.c) / [hal_i2c.h](file:///e:/IGNITION/Inspace_Flight_Software/hal/hal_i2c.h)
Thread-safe master read/write APIs for I2C communication.

#### [NEW] [hal_spi.c](file:///e:/IGNITION/Inspace_Flight_Software/hal/hal_spi.c) / [hal_spi.h](file:///e:/IGNITION/Inspace_Flight_Software/hal/hal_spi.h)
High-performance SPI buffer read/write wrapper (used by the SD card).

#### [NEW] [hal_uart.c](file:///e:/IGNITION/Inspace_Flight_Software/hal/hal_uart.c) / [hal_uart.h](file:///e:/IGNITION/Inspace_Flight_Software/hal/hal_uart.h)
UART interrupt-driven and DMA-ready read/write queues for GPS and LoRa modules.

#### [NEW] [hal_pwm.c](file:///e:/IGNITION/Inspace_Flight_Software/hal/hal_pwm.c) / [hal_pwm.h](file:///e:/IGNITION/Inspace_Flight_Software/hal/hal_pwm.h)
PWM generation wrapper to control servo angles cleanly (50Hz frequency, 1ms - 2ms pulse width).

---

### 3. Drivers Layer (`/drivers`)

#### [NEW] [bmp390.c](file:///e:/IGNITION/Inspace_Flight_Software/drivers/sensors/bmp390.c) / [bmp390.h](file:///e:/IGNITION/Inspace_Flight_Software/drivers/sensors/bmp390.h)
BMP390 barometric sensor driver. Reads pressure/temperature, applies factory calibration coefficients, and calculates relative altitude.

#### [NEW] [bno055.c](file:///e:/IGNITION/Inspace_Flight_Software/drivers/sensors/bno055.c) / [bno055.h](file:///e:/IGNITION/Inspace_Flight_Software/drivers/sensors/bno055.h)
BNO055 absolute orientation sensor driver. Configures the sensor in NDOF mode, reads Euler angles or quaternions directly, and provides raw acceleration/gyro data.

#### [NEW] [mpu6050.c](file:///e:/IGNITION/Inspace_Flight_Software/drivers/sensors/mpu6050.c) / [mpu6050.h](file:///e:/IGNITION/Inspace_Flight_Software/drivers/sensors/mpu6050.h)
Backup IMU driver. Reads acceleration and gyroscope values, applies simple bias calibration.

#### [NEW] [ds3231.c](file:///e:/IGNITION/Inspace_Flight_Software/drivers/sensors/ds3231.c) / [ds3231.h](file:///e:/IGNITION/Inspace_Flight_Software/drivers/sensors/ds3231.h)
RTC driver. Reads and writes timestamp values to DS3231 registers.

#### [NEW] [sd_spi.c](file:///e:/IGNITION/Inspace_Flight_Software/drivers/sensors/sd_spi.c) / [sd_spi.h](file:///e:/IGNITION/Inspace_Flight_Software/drivers/sensors/sd_spi.h)
Direct SPI-based SD Card read/write block driver or a lightweight file logger wrapper. We will include a simplified FAT32 writing layer to save data to standard `.csv` files.

---

### 4. Middleware & Services Layer (`/middleware`)

#### [NEW] [scheduler.c](file:///e:/IGNITION/Inspace_Flight_Software/middleware/scheduler.c) / [scheduler.h](file:///e:/IGNITION/Inspace_Flight_Software/middleware/scheduler.h)
A lightweight cooperative scheduler executing tasks at defined rates:
* 100 Hz: IMU and Barometer reading, state estimation, flight FSM.
* 10 Hz: GPS read, Telemetry downlink packet formulation.
* 1 Hz: Health monitoring, LED blink.

#### [NEW] [ipc.c](file:///e:/IGNITION/Inspace_Flight_Software/middleware/ipc.c) / [ipc.h](file:///e:/IGNITION/Inspace_Flight_Software/middleware/ipc.h)
Lock-free inter-core ring buffers using Pico SDK's hardware spinlocks to pass:
1. Sensor packets from Core 0 to Core 1 (for logging & telemetry).
2. Command packets from Core 1 to Core 0.

#### [NEW] [sensor_manager.c](file:///e:/IGNITION/Inspace_Flight_Software/middleware/sensor_manager.c) / [sensor_manager.h](file:///e:/IGNITION/Inspace_Flight_Software/middleware/sensor_manager.h)
Gathers raw measurements from `bmp390`, `bno055`, `mpu6050`, `ds3231`, and `gps`. Performs bias calibration, performs validity checks (health), and exports a unified state representation.

---

### 5. State Estimation Layer (`/estimation`)

#### [NEW] [kalman_filter.c](file:///e:/IGNITION/Inspace_Flight_Software/estimation/kalman_filter.c) / [kalman_filter.h](file:///e:/IGNITION/Inspace_Flight_Software/estimation/kalman_filter.h)
Fuses barometric altitude (slow, low noise) with vertical acceleration (fast, noisy) using a 1D Linear Kalman Filter to estimate:
* True altitude (meters)
* Vertical velocity (meters/second)
* Acceleration bias (m/s^2)

#### [NEW] [madgwick.c](file:///e:/IGNITION/Inspace_Flight_Software/estimation/madgwick.c) / [madgwick.h](file:///e:/IGNITION/Inspace_Flight_Software/estimation/madgwick.h)
A fallback 6-DOF Madgwick filter to compute quaternions and Euler orientation from the backup `MPU6050` IMU if the primary `BNO055` fails.

---

### 6. Flight Logic Layer (`/flight`)

#### [NEW] [state_machine.c](file:///e:/IGNITION/Inspace_Flight_Software/flight/state_machine.c) / [state_machine.h](file:///e:/IGNITION/Inspace_Flight_Software/flight/state_machine.h)
Tracks flight states and processes transitions based on estimated altitude, velocity, and acceleration.

#### [NEW] [apogee_detect.c](file:///e:/IGNITION/Inspace_Flight_Software/flight/apogee_detect.c) / [apogee_detect.h](file:///e:/IGNITION/Inspace_Flight_Software/flight/apogee_detect.h)
Tracks historical estimated velocities to trigger parachute deployment at true apogee (e.g. 5 consecutive negative velocity estimations).

#### [NEW] [recovery.c](file:///e:/IGNITION/Inspace_Flight_Software/flight/recovery.c) / [recovery.h](file:///e:/IGNITION/Inspace_Flight_Software/flight/recovery.h)
Controls parachute deployment servo angles, enforces safety delays, and monitors safety timeouts.

---

### 7. Telemetry & Communications (`/telemetry` & `/protocols` & `/logger`)

#### [NEW] [telemetry.c](file:///e:/IGNITION/Inspace_Flight_Software/telemetry/telemetry.c) / [telemetry.h](file:///e:/IGNITION/Inspace_Flight_Software/telemetry/telemetry.h)
Formats telemetry data into binary and ASCII outputs.
* Binary Packet: Matching the specified `TelemetryPacket` (header, sequence, timestamp, state, altitude, velocity, acceleration, temperature, GPS, flags, checksum).
* ASCII Stream: Formats debug outputs (`$T`, `$G`, `$S`) for the USB Serial console.

#### [NEW] [gps_nmea.c](file:///e:/IGNITION/Inspace_Flight_Software/protocols/gps_nmea.c) / [gps_nmea.h](file:///e:/IGNITION/Inspace_Flight_Software/protocols/gps_nmea.h)
Parses NMEA `GGA` and `RMC` packages received over UART1.

#### [NEW] [logger.c](file:///e:/IGNITION/Inspace_Flight_Software/logger/logger.c) / [logger.h](file:///e:/IGNITION/Inspace_Flight_Software/logger/logger.h)
Manages writing flight telemetry logs to the SD Card inside a background loop on Core 1.

---

### 8. Application Layer (`/app`)

#### [NEW] [main.c](file:///e:/IGNITION/Inspace_Flight_Software/app/main.c)
Initializes hardware, starts Core 1, and begins the main 100 Hz scheduling loop on Core 0.

#### [NEW] [core_manager.c](file:///e:/IGNITION/Inspace_Flight_Software/app/core_manager.c) / [core_manager.h](file:///e:/IGNITION/Inspace_Flight_Software/app/core_manager.h)
Launches the secondary core and manages inter-core safety spinlocks.

---

### 9. Build Setup

#### [NEW] [CMakeLists.txt](file:///e:/IGNITION/Inspace_Flight_Software/CMakeLists.txt)
Main CMake configuration linking the Raspberry Pi Pico SDK, activating multicore features (`pico_multicore`), configuring UART/I2C/SPI interfaces, and generating the final `.uf2` flashing image.

---

## Verification Plan

### 1. Host-based Unit Tests
We will build host-runnable validation tests under `/tests` to verify state transitions and filters:
* `test_flight_state.c`: Tests transitions (Idle -> Ascent -> Coast -> Apogee -> Recovery -> Landed).
* `test_filters.c`: Verifies the 1D Kalman filter converges given simulated noisy ascent profile data.
* `test_telemetry.c`: Tests packet integrity, serialization, and XOR checksum calculation.

### 2. Hardware Simulation / Validation
* Simulate the flight state progression by feeding test sensor values (injected simulation mode) to verify apogee detection under extreme acceleration/deceleration.
* Verify the recovery servo PWM output changes to the open position (e.g. 90 degrees) when transitioning into `PAYLOAD_SEPARATION`.
* Verify battery voltage monitoring, telemetry link diagnostics, and mutual heartbeat resets.

---

## Open Questions & Review

1. **Pico SDK and ARM Toolchain Setup**:
   * As the compiler `arm-none-eabi-gcc` and the Pico SDK are not present, we will clone the SDK and install the compiler via `winget` as part of our setup. Is this approved?
2. **SD Card File System**:
   * Do you prefer a standard FATFS library (to log directly to standard readable `.csv` files on the SD card), or a raw SPI block logging system? (We recommend a lightweight FATFS integration).
3. **Primary Orientation Output**:
   * Since the BNO055 has an onboard fusion engine, we will read the fused quaternion/Euler angles directly. However, we'll also implement a Madgwick filter fusing MPU6050 data as a backup. Does this match your requirements?
