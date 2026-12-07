# Power Stack Pico - MicroPython Flight Software

Firmware for the **Power Stack Pico** running MicroPython. It provides bidirectional telemetry & command bridging, battery monitoring, backup sensor data streaming (MPU6050 & BMP280), and parachute deployment MOSFET firing.

---

## 1. Hardware Pinout & Wiring

### A. Inter-Pico Link (Sensor Stack Pico $\longleftrightarrow$ Power Stack Pico)
| Sensor Stack Pico Pin | Power Stack Pico Pin | Signal Function | Description |
| :--- | :--- | :--- | :--- |
| **GP8** (Pin 11, UART1 TX) | **GP5** (Pin 7, UART1 RX) | Sensor TX $\to$ Power RX | Sensor Stack telemetry & deploy commands |
| **GP9** (Pin 12, UART1 RX) | **GP4** (Pin 6, UART1 TX) | Sensor RX $\leftarrow$ Power TX | Uplink telecommands & backup sensor data |
| **GND** (Pin 3/8/38) | **GND** (Pin 3/8/38) | Common Ground | Essential reference ground |

### B. E220 / E32 LoRa Transceiver Wiring (Power Stack Pico)
| Power Stack Pico Pin | E220 LoRa Module Pin | Direction | Description |
| :--- | :--- | :--- | :--- |
| **GP0** (Pin 1, UART0 TX) | **RXD** | Output | Telemetry downlink to ground station |
| **GP1** (Pin 2, UART0 RX) | **TXD** | Input | Ground telecommands from ground station |
| **GP10** (Pin 14) | **AUX** | Input (Pull-Up) | LoRa buffer status (HIGH = Ready / Idle) |
| **GP13** (Pin 17) | **M0 & M1** | Output | Driven LOW (`0`) for Normal Transceiver Mode |
| **3V3** or **VBUS** | **VCC** | Power | Power supply for LoRa module |
| **GND** | **GND** | Ground | Ground reference |

### C. Actuators & Sensors on Power Stack
| Power Stack Pico Pin | Component | Description |
| :--- | :--- | :--- |
| **GP15** (Pin 20) | Recovery Parachute MOSFET Gate | Active-HIGH gate drive. Includes 3.0s auto cutoff |
| **GP26** (Pin 31, ADC0) | Battery Voltage Divider | Resistor divider to monitor main flight battery |
| **GP27** (Pin 32, ADC1) | Battery Current Shunt | Optional analog current sensor |
| **GP6** (Pin 9, I2C1 SDA) | BMP280 & MPU6050 SDA | Optional backup sensors for mid-flight failover |
| **GP7** (Pin 10, I2C1 SCL) | BMP280 & MPU6050 SCL | Optional backup sensors for mid-flight failover |

---

## 2. Installation & Quick Start

1. Install MicroPython onto your Power Stack Raspberry Pi Pico (if not already installed).
2. Open **Thonny IDE** (or your preferred editor).
3. Connect the Power Stack Pico via USB.
4. Copy [`power_stack/main.py`](file:///home/oslowtech/Documents/Projects/Inspace_Flight_Software/power_stack/main.py) directly onto the Pico's root filesystem as `main.py`.
5. Reset the Pico. `main.py` will automatically start and run the bridge.

---

## 3. How It Operates

### 1. Telemetry Downlink Relay
- The Sensor Stack Pico outputs telemetry packets and `$S,...` event strings via GP8 at 115200 baud.
- The Power Stack Pico receives them on GP5, checks LoRa AUX status (GP10), and transmits them over LoRa (GP0/1) at 9600 baud to the ground station.

### 2. Telecommand Uplink Relay
- When ground sends a command (e.g. `A` for ARM, `D` for DISARM, `M` for PAD mode, `W` for WIPE cache), the LoRa module receives it.
- The Power Stack Pico reads it from GP1 and immediately writes it via GP4 to the Sensor Stack Pico's GP9.
- The Sensor Stack executes the command within 10ms.

### 3. Safety State Lockout Enforcement
- **ARMED $\to$ SAFE**: Blocked! The rocket cannot be put into SAFE mode while ARMED. The operator must send `D` (DISARM) first, then `X` or `SAFE`.
- **IN-FLIGHT Lockout**: Once launched (`POWERED_ASCENT`, `COAST`, `APOGEE`, `DESCENT`, `LANDED`), all ground telecommands to disarm or switch modes are strictly blocked.

### 4. Dual-MOSFET Parachute Deployment (Local GP2 + Remote Power Stack)
- **Local Sensor Stack GP2**: Direct hardware gate drive to fire the local recovery pyrotechnic MOSFET on GP2 with an automated **3.0-second safety cutoff** (`RECOVERY_MOSFET_PULSE_DURATION_MS`).
- **Remote Power Stack GP15**: When deployment triggers, the Sensor Stack transmits `$DEPLOY,1\r\n` over UART. The Power Stack Pico immediately energizes its local MOSFET gate (GP15) with an automated **3.0-second safety cutoff** (`MOSFET_MAX_ON_MS`).
- Both MOSFETs safely cut power after 3 seconds to protect e-matches, pyro charges, and batteries from thermal runaway or continuous short circuit.

### 5. Automated Sensor Failover
- Every 200ms (5 Hz), the Power Stack sends a `$PWR` packet containing battery voltage, current, BMP280 pressure/temp/altitude, and MPU6050 accel/gyro.
- If the primary BMP390 or BNO055 on the Sensor Stack ever disconnects or fails, the flight software seamlessly switches to the Power Stack backup data without stalling flight estimation!

