# Rocket Flight State Machine Transitions & Thresholds Reference

This document defines the mathematical conditions, states, and configurable thresholds of the flight state machine (FSM) implemented in the Ignitia Rocket Flight Computer.

---

## 1. Flight State Diagram

```
[BOOT]
  │ (Boot verification complete)
  ▼
[PAD_IDLE]
  │ (Armed AND Accel >= 2.5g for 3 samples)
  ▼
[POWERED_ASCENT]
  │ (Accel < 0.5g for 5 samples)
  ▼
[COAST] ──── (Elapsed time >= 30s) ────┐
  │                                     │
  │ (Velocity < -0.5m/s for 5 samples   │
  │  AND Altitude >= 30m)               │
  ▼                                     ▼
[APOGEE_DETECTED] ◄─────────────────────┘
  │ (Delay >= 500ms)
  ▼
[PAYLOAD_SEPARATION]
  │ (Parachute deployed)
  ▼
[DESCENT]
  │ (Alt < 10m AND |Vel| < 0.3m/s for 50 samples)
  ▼
[LANDED]
  │ (Flushed logs & disarmed actuators)
  ▼
[SAFE]
```

---

## 2. State Transition Conditions & Configuration Thresholds

The flight state machine operates at a deterministic frequency of **100 Hz** (10ms check intervals) on Core 0.

### Transition 1: BOOT ──► PAD_IDLE
* **Description**: Checks that the microcontrollers and core sensors have booted up and established valid I2C/UART bus communications.
* **Condition**: `sensor_manager_init() == true`
* **Trigger Event**: All healthy sensors are registered; the barometer takes 50 samples to average and calibrate the relative launch-pad ground reference pressure ($P_0$).

### Transition 2: PAD_IDLE ──► POWERED_ASCENT
* **Description**: Detects high G-forces during motor ignition to initiate flight mode.
* **Pre-requisite**: System must be armed (`system_armed == true`).
* **Condition**: Vertical Acceleration $a_z \ge$ Launch Threshold for $N$ consecutive samples.
* **Inequality**: 
  $$a_z \ge 2.5\text{ g}$$
* **Config Constants** ([mission_config.h](file:///e:/IGNITION/Inspace_Flight_Software/config/mission_config.h)):
  * `LAUNCH_ACCEL_THRESHOLD_G = 2.5f` (g)
  * `LAUNCH_CONSECUTIVE_SAMPLES = 3` (30ms validation time)

### Transition 3: POWERED_ASCENT ──► COAST
* **Description**: Detects motor burnout when acceleration drops, indicating the rocket is coasting upward.
* **Condition**: Vertical Acceleration $a_z <$ Burnout Threshold for $N$ consecutive samples.
* **Inequality**:
  $$a_z < 0.5\text{ g}$$
* **Config Constants** ([mission_config.h](file:///e:/IGNITION/Inspace_Flight_Software/config/mission_config.h)):
  * `BURNOUT_ACCEL_THRESHOLD_G = 0.5f` (g)
  * `BURNOUT_CONSECUTIVE_SAMPLES = 5` (50ms validation time)

### Transition 4: COAST ──► APOGEE_DETECTED
* **Description**: Triggers parachute deployment at the absolute apex of the flight. Has primary and backup rules:
* **Primary Condition (Kalman Velocity + Altitude Floor)**:
  Estimated vertical velocity $v_z \le$ Apogee Threshold for $N$ samples, AND relative altitude $h \ge$ minimum safety height.
  * **Inequalities**:
    $$v_z < -0.5\text{ m/s}$$
    $$h \ge 30.0\text{ m}$$
  * **Config Constants**:
    * `APOGEE_VELOCITY_THRESHOLD_MS = -0.5f` (m/s)
    * `APOGEE_CONSECUTIVE_SAMPLES = 5` (50ms validation time)
    * `RECOVERY_MIN_ALTITUDE_M = 30.0f` (meters - prevents accidental pad/ground test triggers)
* **Backup Condition (Safety Timeout)**:
  Forced deployment if the elapsed time since launch exceeds a safety ceiling, covering any Kalman filter drift.
  * **Inequality**:
    $$t_{flight} \ge 30.0\text{ seconds}$$
  * **Config Constants**:
    * `RECOVERY_SAFETY_TIMEOUT_S = 30` (seconds)

### Transition 5: APOGEE_DETECTED ──► PAYLOAD_SEPARATION
* **Description**: Delays parachute actuation slightly after true apogee to let the vehicle stabilize.
* **Condition**: Elapsed time in state $t_{state} \ge$ Deployment Delay.
* **Inequality**:
  $$t_{state} \ge 500\text{ ms}$$
* **Config Constants**:
  * `RECOVERY_DEPLOY_DELAY_MS = 500` (ms)

### Transition 6: PAYLOAD_SEPARATION ──► DESCENT
* **Description**: Deploys the recovery system.
* **Trigger Event**: Recovery servo is turned to open angle.
* **Config Constants**:
  * `SERVO_DEPLOYED_ANGLE = 90` (degrees)

### Transition 7: DESCENT ──► LANDED
* **Description**: Detects that the vehicle has touched down.
* **Condition**: Estimated altitude $h$ is close to ground level AND estimated velocity $v_z$ is near zero for $N$ consecutive samples.
* **Inequalities**:
  $$h < 10.0\text{ m}$$
  $$|v_z| < 0.3\text{ m/s}$$
* **Config Constants**:
  * `LANDED_ALTITUDE_THRESHOLD_M = 10.0f` (meters)
  * `LANDED_VELOCITY_THRESHOLD_MS = 0.3f` (m/s)
  * `LANDED_CONSECUTIVE_SAMPLES = 50` (500ms validation time)

### Transition 8: LANDED ──► SAFE
* **Description**: Enters passive standby waiting for retrieval.
* **Trigger Event**: Parachute servo returns to armed lock to save load, telemetry beacons gps coordinates, and SD logs are synchronized.
