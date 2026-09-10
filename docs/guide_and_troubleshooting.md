# Guide & Troubleshooting Document: Ignitia Rocket Flight Computer

This document provides a step-by-step guide to compile, flash, run, and troubleshoot the Ignitia Rocket Flight Computer (FC) software stack on the RP2040-Zero.

---

## 1. Onboard RGB LED Diagnostics Reference

The RP2040-Zero features an onboard WS2812 RGB LED driven by our dedicated PIO peripheral block. The flight computer uses color coding and flashing frequencies to report real-time system health and flight status:

| LED Color | Pattern | System State / Phase | Action / Meaning |
|:---:|:---:|---|---|
| **Blue** | **Solid** | `STATE_BOOT` | Microcontroller booting up and running sensor self-tests. |
| **Green** | **Solid** | `STATE_PAD_IDLE` | **Ready for Launch**. All sensors healthy, GPS has satellite lock and fix. |
| **Yellow** | **Solid** | `STATE_PAD_IDLE` (Degraded) | **Ready with warning**. Critical sensors OK, but **no GPS fix**. Safe to launch. |
| **Red** | **Blinking (1 Hz)** | Critical Error | **Do NOT Launch**. BMP390 or BNO055 initialized unsuccessfully, or SD card failed. Check serial output for details. |
| **Green** | **Blinking (2 Hz)** | `STATE_PAD_IDLE` (Armed) | **Armed for launch**. Accelerometer is active and checking for launch G-forces. |
| **Purple** | **Blinking (4 Hz)** | `STATE_POWERED_ASCENT` / `STATE_COAST` | **In Flight**. Rocket motor active or coasting towards apogee. |
| **Cyan** | **Blinking (2 Hz)** | `STATE_APOGEE` / `STATE_DESCENT` | **Parachute Deployed**. Actuator has triggered separation and rocket is descending. |
| **Orange** | **Solid** | `STATE_LANDED` | **Rocket Landed**. Altitude stabilized, SD card buffers flushed and logs closed. |
| **White** | **Solid** | `STATE_SAFE` | **Safe Mode**. Actuators fully disarmed. passive beacon active waiting for retrieval. |

---

## 2. Telecommands Guide (How to Run)

The Ignitia Flight Computer supports a bidirectional telecommand interface over both the **USB-C Debug connection (115200 baud)** and the **LoRa E32-433T20D UART link (9600 baud)**.

### How to Run Commands
1. **Using USB Serial**:
   * Connect your RP2040-Zero via USB-C.
   * Open a serial monitor program (such as Putty, VS Code Serial Monitor, or the Arduino Serial Monitor).
   * Select the appropriate COM port, configure the speed to `115200` baud.
   * Simply press the desired key (e.g. `a` to arm) in your terminal. Commands are processed character-by-character.
2. **Using LoRa Radio (Field Operation)**:
   * Power the rocket flight computer via battery pack.
   * Connect a corresponding ground station E32 LoRa transceiver to your laptop or remote.
   * Transmit single-character packets matching the bindings at `9600` baud.

### Telecommands Registry

| Key | Telecommand | Function | FSM Response |
|:---:|---|---|---|
| **`a`** | **Arm System** | Arms the flight computer on the pad. | LED begins flashing Green. Telemetry emits `$S,timestamp,SYSTEM ARMED`. |
| **`d`** | **Disarm System** | Returns the flight computer to pad idle. | LED returns to Solid Green/Yellow. Emits `$S,timestamp,SYSTEM DISARMED`. |
| **`t`** | **Test Servo** | Performs an actuator diagnostic sweep. | Parachute servo opens to 90° for 1.5s then locks back to 10°. Emits test events. |
| **`c`** | **Calibrate** | Calibrates reference ground level. | Re-samples pressure and sets relative altitude to 0.0m. Emits calibration events. |
| **`s`** | **Status** | Requests diagnostics report. | Emits ASCII debugging statistics showing sensor status bitfields. |
| **`r`** | **Reboot** | Hard reset. | Triggers watchdog to perform a clean processor reboot. |
| **`p`** | **Ping** | Connection check. | Instantly responds with `$S,timestamp,PONG` event. |

> [!CAUTION]
> **Safety Interlock**: To prevent accidental parachute deployment or system shutdown during critical phases, the commands `a`, `d`, `t`, `c`, and `r` are **ignored** once the state changes to `STATE_POWERED_ASCENT` (launch detected). Only `s` (status) and `p` (ping) remain active during flight.

---

## 3. Quick Build & Flash Guide

### Prerequisites
* **ARM GNU Toolchain**: Installed at `C:\Program Files (x86)\Arm GNU Toolchain arm-none-eabi\14.2 rel1`
* **CMake**: Version 3.13+
* **Ninja Build System**: Installed
* **Python 3**: Installed (used for packaging the binary to `.uf2` format)
* **Pico SDK**: Cloned at `C:\pico-sdk` (automatically configured)

### Step-by-Step Compilation

Open a PowerShell terminal in the repository root (`E:\IGNITION\Inspace_Flight_Software`) and execute:

```powershell
# 1. Configure the build directory
cmake -G Ninja -S . -B build -DPICO_TOOLCHAIN_PATH="C:/Program Files (x86)/Arm GNU Toolchain arm-none-eabi/14.2 rel1" -DCMAKE_MAKE_PROGRAM="C:/Users/VICTUS/AppData/Local/Microsoft/WinGet/Packages/Ninja-build.Ninja_Microsoft.Winget.Source_8wekyb3d8bbwe/ninja.exe"

# 2. Compile the target binary (.elf)
cmake --build build

# 3. CMake generates the raw flash image (.bin), linker map, and UF2 file automatically.
```

The project disables the SDK's native `picotool` build by default because old
MinGW installations do not provide the Windows headers and C++ support it
requires. UF2 generation is handled by the repository's Python converter, so
the Ninja build produces `build/inspace_flight_software.uf2` directly.

### Flashing Instructions
1. Unplug your RP2040-Zero.
2. Hold down the white **BOOTSEL** button on the RP2040-Zero.
3. Plug in the USB-C cable while holding the button.
4. Release the **BOOTSEL** button. A USB drive named `RPI-RP2` will appear on your computer.
5. Drag and drop [build/inspace_flight_software.uf2](file:///e:/IGNITION/Inspace_Flight_Software/build/inspace_flight_software.uf2) onto the drive.
6. The board will automatically flash the firmware, reboot, and start running.

---

## 4. Hardware Interfacing & Pin Diagnostics

### Wiring Verification Map
Check your physical connection pads against this RP2040-Zero pin diagram:

```
                    RP2040-Zero
                   ┌───────────┐
              3V3 ─┤1        22├─ GND
              GND ─┤2        21├─ GP15 ──► Parachute Servo PWM (50Hz)
                  ─┤3        20├─ GP14 
       LoRa TX ◄── GP0 ─┤4        19├─ GP13 ──► SD CS (GPIO)
       LoRa RX ──► GP1 ─┤5        18├─ GP12 ◄── SD MISO (SPI1 RX)
       TVC PWM ◄── GP2 ─┤6        17├─ GP11 ──► SD MOSI (SPI1 TX)
       TVC PWM ◄── GP3 ─┤7        16├─ GP10 ──► SD SCK (SPI1 SCK)
     I2C0 SDA ◄───► GP4 ─┤8        15├─ GP9  ◄── GPS RX (UART1 RX)
     I2C0 SCL ◄───► GP5 ─┤9        14├─ GP8  ──► GPS TX (UART1 TX)
                  ─┤10       13├─ GP16 ──► WS2812 RGB Status LED
                       └───────────┘
```

---

## 5. Troubleshooting Guide

### Issue A: "Sensor Manager: BNO055/MPU6050/BMP390 init FAILED"

> [!NOTE]
> This indicates that one or more sensors failed to respond over the shared I2C0 bus on GP4/GP5.

1. **Check Hardware Pull-Ups**:
   The RP2040-Zero does not have onboard pull-ups on GP4/GP5. Make sure you have external **4.7kΩ pull-up resistors** connected from GP4 (SDA) and GP5 (SCL) to the 3.3V rail.
2. **Verify I2C Address Jumper configurations**:
   * **BNO055** should have its AD0 pin pulled low (`0x28`).
   * **MPU6050** MUST have its AD0 pin pulled high to 3.3V (`0x69`). If it is pulled low (`0x68`), it will conflict with the **DS3231 RTC** (`0x68`) and crash the I2C bus.
   * **BMP390** should have its SDO pin pulled high (`0x77`).
3. **Verify Supply Voltage**:
   Ensure all sensors are powered from the low-noise 3.3V sensor regulator rail, not the noisy 5V servo rail.

### Issue B: "Logger: ERROR: SD Card initialization failed"

> [!WARNING]
> Indicates SPI communications with the MicroSD card could not be established.

1. **SPI1 Pinout Check**:
   Ensure MOSI is connected to GP11, MISO to GP12, SCK to GP10, and CS to GP13.
2. **Formatting**:
   Although our logger writes raw blocks sequentially to protect data integrity, the card controller must be configured in SPI mode. Ensure your MicroSD card is formatted as **FAT32** (having a MBR partition table) prior to insertion so the sector indexing maps correctly.
3. **Power Drops**:
   Servos drawing peak currents can cause transient voltage drops on the 3.3V rail, resetting the SD card. Place a **100µF capacitor** close to the SD card adapter VCC and GND terminals to decouple noise.

### Issue C: No GPS fixes or data stream output

1. **Check RX/TX lines**:
   Ensure RP2040 GP8 (GPS TX) goes to GPS RX, and GP9 (GPS RX) goes to GPS TX.
2. **Outdoor visibility**:
   GPS signals cannot penetrate concrete ceilings. Bring the receiver outdoors or close to a window. A valid GPS lock is indicated when the `$G` sentences start streaming.

### Issue D: Compiler 'arm-none-eabi-gcc' not found during CMake

1. Ensure the Arm toolchain folder is correctly written in your CMake configuration command:
   `-DPICO_TOOLCHAIN_PATH="C:/Program Files (x86)/Arm GNU Toolchain arm-none-eabi/14.2 rel1"`
2. If the folder name contains spaces, verify it is enclosed in **double quotes** exactly.

### Issue E: CMake cannot find a build program corresponding to "Ninja"

1. Ensure Ninja is installed and make sure you pass the exact path using `-DCMAKE_MAKE_PROGRAM="..."`.
2. Check that the path ends with `ninja.exe`.
