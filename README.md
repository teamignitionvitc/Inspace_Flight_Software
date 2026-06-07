# Inspace Flight Software

This repository contains a production-quality, scalable, and modular flight software architecture designed for custom Rocket Flight Computers based on the RP2040-Zero (Raspberry Pi Pico SDK).

## System Architecture

The flight software follows a strictly layered aerospace architecture to ensure maximum reliability and safety:

1. **Application Layer**: Manages core initialization and high-level execution.
2. **Middleware Layer**: Handles inter-processor communication (IPC), task scheduling, and sensor data aggregation.
3. **Estimation / Control / Flight Layers**: The "brains" of the rocket (Kalman filters, flight state machine, PID controllers).
4. **Drivers Layer**: External component drivers (IMUs, Barometers, Servos) that ONLY interact with the HAL.
5. **Hardware Abstraction Layer (HAL)**: The only layer permitted to talk directly to the hardware/Pico SDK.

### Dual-Core Allocation

The system leverages the RP2040's dual-core architecture to isolate flight-critical tasks from non-critical tasks. Lock-free queues (IPC) are used to safely share data between the cores without causing blocking delays.

* **CORE 0 (Flight Critical)**: Runs at a high deterministic frequency. Handles sensor acquisition, the Kalman filter, flight state machine, event detection (launch, burnout, apogee), parachute recovery logic, and active fin control (TVC).
* **CORE 1 (Non-Critical)**: Handles asynchronous or potentially blocking operations such as LoRa/XBee telemetry, GPS NMEA parsing, and writing logs to the SD card. If an SD card fails or telemetry crashes, Core 0 remains entirely unaffected.

---

## Directory Structure & File Responsibilities

### `/app` (Application Layer)
* **`main.c`**: The primary entry point. Initializes the HAL, middleware, launches Core 1, and starts the task scheduler for both cores.
* **`core_manager.c/.h`**: Manages RP2040 core delegation and spinlocks.

### `/config` (Configuration Layer)
* **`board_config.h`**: Hardware pin mappings, SPI/I2C configurations, and baud rates.
* **`feature_config.h`**: Compile-time flags to easily toggle features like LoRa, GPS, SD logging, or Active Fins.
* **`mission_config.h`**: Flight-specific parameters (e.g., parachute deployment altitudes, pyro timing, detection thresholds).
* **`config.h`**: Master include file that aggregates all configuration headers.

### `/control` (Actuation & Stabilization)
* **`pid.c/.h`**: A reusable Proportional-Integral-Derivative (PID) controller implementation with anti-windup clamping.
* **`fin_controller.c/.h`**: Active fin control logic for rocket roll-stabilization or Thrust Vector Control (TVC), translating PID outputs into servo PWM commands.

### `/estimation` (State Estimation)
* **`kalman_filter.c/.h`**: A 1D/3D Kalman filter that fuses noisy accelerometer process data with barometer measurement data to produce a clean, mathematical estimate of the rocket's current altitude and velocity.

### `/flight` (Mission Logic)
* **`state_machine.c/.h`**: The master flight state machine. Transitions the rocket through states like `PAD_IDLE`, `POWERED_ASCENT`, `COAST`, `APOGEE_DETECTED`, `MAIN_DEPLOYED`, etc.
* **`apogee_detect.c/.h`**: Logic to detect the apex of the flight using consecutive negative velocity checks.
* **`recovery.c/.h`**: Pyrotechnic parachute deployment handling and e-match continuity sensing.

### `/hal` (Hardware Abstraction Layer)
* **`hal_gpio.c/.h`**: Digital pin read/write/toggle operations.
* **`hal_timer.c/.h`**: Microsecond/millisecond deterministic timing and delays.
* **`hal_spi.c/.h` & `hal_i2c.c/.h`**: Communication interfaces for sensors.
* **`hal_pwm.c/.h`**: Pulse-width modulation APIs for driving servos.
*(Note: The HAL prevents higher layers from directly referencing the Pico SDK, enabling easy porting to other microcontrollers like STM32 in the future).*

### `/middleware` (System Services)
* **`scheduler.c/.h`**: A cooperative task scheduler that runs registered functions at precise frequencies (e.g., IMU at 500Hz, Flight Logic at 50Hz).
* **`ipc.c/.h`**: Lock-free Inter-Processor Communication ring buffers. Safely moves telemetry packets from Core 0 to Core 1.
* **`sensor_manager.c/.h`**: Abstracted data collection. Gathers data from drivers, synchronizes timestamps, and provides a unified `sensor_data_t` struct to the flight computer.

### `/drivers` (Hardware Interfaces)
* **`/sensors`**: Device-specific C drivers for components like the ICM42688 (IMU), BMI088 (IMU), and BMP388/MS5611 (Barometers).
* **`/actuators`**: Drivers for handling specific servo motors or pyro channels.

### `/telemetry`, `/protocols`, & `/logger` (Comms & Data)
* **`telemetry/`**: Handles creating packets, encoding data, and validating integrity using CRCs.
* **`protocols/`**: Implementations for specific communication interfaces (e.g., GPS NMEA sentence parsers, LoRa radio stacks).
* **`logger/`**: High-speed circular buffers and flight event logging designed to eventually flush to an SD Card or internal Flash via Core 1.