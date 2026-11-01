"""
=============================================================================
POWER STACK PICO - FLIGHT SOFTWARE (MicroPython)
=============================================================================
Hardware Platform: Raspberry Pi Pico (RP2040)
Firmware Role    : Telemetry Transceiver, Command Bridge, Battery Monitor,
                   Backup Sensor Fusion, and Parachute Deployment MOSFET Driver.

Inter-Pico Wiring (Between Sensor Stack Pico and Power Stack Pico):
  Sensor Stack GP8 (UART1 TX)  -->  Power Stack GP5 (UART1 RX)
  Sensor Stack GP9 (UART1 RX)  <--  Power Stack GP4 (UART1 TX)
  GND                          <--  GND

LoRa Transceiver Wiring (E220 / E32 Module on Power Stack Pico):
  Power Stack GP0 (UART0 TX)   -->  E220 RXD
  Power Stack GP1 (UART0 RX)   <--  E220 TXD
  Power Stack GP10             <--  E220 AUX (Input, Pull-Up, High=Idle/Ready)
  Power Stack GP13             -->  E220 M0 & M1 (Tied together, 0=Normal Mode)
  3V3 / VBUS                   -->  E220 VCC
  GND                          -->  E220 GND

Actuators & Sensors on Power Stack:
  Power Stack GP15             -->  Recovery Parachute MOSFET Gate (Active HIGH)
  Power Stack GP26 (ADC0)      -->  Battery Voltage Divider (Default ratio 4.0:1)
  Power Stack GP27 (ADC1)      -->  Battery Current Sensor (Optional)
  Power Stack GP6 (I2C1 SDA)   -->  BMP280 & MPU6050 SDA (Optional backup sensors)
  Power Stack GP7 (I2C1 SCL)   -->  BMP280 & MPU6050 SCL (Optional backup sensors)
=============================================================================
"""

import time
import struct
import machine
import _thread
from machine import Pin, UART, ADC, I2C

# =============================================================================
# PIN & PERIPHERAL CONFIGURATION
# =============================================================================
# 1. LoRa Transceiver (UART 0)
LORA_UART_ID     = 0
LORA_BAUDRATE    = 9600
PIN_LORA_TX      = 0      # GP0 -> E220 RXD
PIN_LORA_RX      = 1      # GP1 -> E220 TXD
PIN_LORA_AUX     = 10     # GP10 <- E220 AUX
PIN_LORA_MODE    = 13     # GP13 -> E220 M0 & M1 (tied to same pin)

# 2. Inter-Pico Sensor Stack Link (UART 1)
SENSOR_UART_ID   = 1
SENSOR_BAUDRATE  = 115200 # High-speed link to Sensor Stack Pico
PIN_SENSOR_TX    = 4      # GP4 (TX) -> Sensor Stack GP9 (RX)
PIN_SENSOR_RX    = 5      # GP5 (RX) <- Sensor Stack GP8 (TX)

# 3. Recovery MOSFET Gate Pin
PIN_RECOVERY_MOSFET = 15  # GP15 (Active HIGH)
MOSFET_MAX_ON_MS    = 3000 # Safety timeout: automatically turns off after 3.0s

# 4. Battery Monitoring (ADC)
PIN_ADC_VBAT     = 26     # GP26 / ADC0
PIN_ADC_IBAT     = 27     # GP27 / ADC1
VBAT_DIVIDER_RATIO = 4.0  # R1=30k, R2=10k -> 4.0x multiplier (adjust for your divider)
ADC_VREF         = 3.3

# 5. Backup I2C Sensors (Optional MPU6050 & BMP280)
I2C_ID           = 1
PIN_I2C_SDA      = 6      # GP6
PIN_I2C_SCL      = 7      # GP7
I2C_FREQ         = 100000 # 100 kHz standard mode

# Onboard LED indicator
led = Pin(25, Pin.OUT)


# =============================================================================
# EMBEDDED DRIVERS: BMP280, MPU6050, ADC
# =============================================================================

class BMP280Driver:
    """Compact pure-MicroPython BMP280 Barometer & Thermometer Driver."""
    def __init__(self, i2c, addr=0x76):
        self.i2c = i2c
        self.addr = addr
        self.calib = {}
        self.t_fine = 0
        self.ok = False
        try:
            # Check Chip ID (0x58 for BMP280, 0x60 for BME280)
            chip_id = self.i2c.readfrom_mem(self.addr, 0xD0, 1)[0]
            if chip_id in (0x58, 0x56, 0x57, 0x60):
                self._read_calibration()
                # Ctrl Meas: Temperature oversampling x2, Pressure oversampling x16, Normal mode
                self.i2c.writeto_mem(self.addr, 0xF4, bytes([0x57]))
                # Config: Standby 0.5ms, Filter coeff 16
                self.i2c.writeto_mem(self.addr, 0xF5, bytes([0x10]))
                self.ok = True
                print("[BMP280] Detected successfully at 0x%02X (Chip ID: 0x%02X)" % (self.addr, chip_id))
            else:
                print("[BMP280] Unexpected Chip ID: 0x%02X" % chip_id)
        except Exception as e:
            print("[BMP280] Not detected or disabled:", e)
            self.ok = False

    def _read_calibration(self):
        data = self.i2c.readfrom_mem(self.addr, 0x88, 24)
        c = struct.unpack('<HhhHhhhhhhhh', data)
        self.calib['T1'], self.calib['T2'], self.calib['T3'] = c[0], c[1], c[2]
        self.calib['P1'], self.calib['P2'], self.calib['P3'] = c[3], c[4], c[5]
        self.calib['P4'], self.calib['P5'], self.calib['P6'] = c[6], c[7], c[8]
        self.calib['P7'], self.calib['P8'], self.calib['P9'] = c[9], c[10], c[11]

    def read(self):
        if not self.ok:
            return 0.0, 0.0, 0.0
        try:
            data = self.i2c.readfrom_mem(self.addr, 0xF7, 6)
            p_raw = (data[0] << 12) | (data[1] << 4) | (data[2] >> 4)
            t_raw = (data[3] << 12) | (data[4] << 4) | (data[5] >> 4)

            # Compensate temperature
            v1 = (((t_raw >> 3) - (self.calib['T1'] << 1)) * self.calib['T2']) >> 11
            v2 = (((((t_raw >> 4) - self.calib['T1']) * ((t_raw >> 4) - self.calib['T1'])) >> 12) * self.calib['T3']) >> 14
            self.t_fine = v1 + v2
            temp = float((self.t_fine * 5 + 128) >> 8) / 100.0

            # Compensate pressure
            v1 = self.t_fine - 128000
            v2 = v1 * v1 * self.calib['P6']
            v2 = v2 + ((v1 * self.calib['P5']) << 17)
            v2 = v2 + (self.calib['P4'] << 35)
            v1 = ((v1 * v1 * self.calib['P3']) >> 8) + ((v1 * self.calib['P2']) << 12)
            v1 = (((1 << 47) + v1) * self.calib['P1']) >> 33
            if v1 == 0:
                return 0.0, temp, 0.0
            p = 1048576 - p_raw
            p = int((((p << 31) - v2) * 3125) / v1)
            v1 = (self.calib['P9'] * (p >> 13) * (p >> 13)) >> 25
            v2 = (self.calib['P8'] * p) >> 19
            press = float(((p + v1 + v2) >> 8) + (self.calib['P7'] << 4)) / 256.0

            # Altitude estimate using standard barometric formula
            alt = 44330.0 * (1.0 - (press / 101325.0) ** 0.190295)
            return press, temp, alt
        except Exception:
            return 0.0, 0.0, 0.0


class MPU6050Driver:
    """Compact pure-MicroPython MPU6050 6-Axis IMU Driver."""
    def __init__(self, i2c, addr=0x68):
        self.i2c = i2c
        self.addr = addr
        self.ok = False
        try:
            # Wake up MPU6050 from sleep mode (PWR_MGMT_1 = 0)
            self.i2c.writeto_mem(self.addr, 0x6B, bytes([0x00]))
            time.sleep_ms(10)
            # Accel config: +/- 8g (AFS_SEL = 2)
            self.i2c.writeto_mem(self.addr, 0x1C, bytes([0x10]))
            # Gyro config: +/- 1000 deg/s (FS_SEL = 2)
            self.i2c.writeto_mem(self.addr, 0x1B, bytes([0x10]))
            self.ok = True
            print("[MPU6050] Detected successfully at 0x%02X" % self.addr)
        except Exception as e:
            print("[MPU6050] Not detected or disabled:", e)
            self.ok = False

    def read(self):
        if not self.ok:
            return 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        try:
            data = self.i2c.readfrom_mem(self.addr, 0x3B, 14)
            ax, ay, az, _, gx, gy, gz = struct.unpack('>hhhhhhh', data)
            # Scale +/- 8g -> 4096 LSB/g
            ax_g = ax / 4096.0
            ay_g = ay / 4096.0
            az_g = az / 4096.0
            # Scale +/- 1000 deg/s -> 32.8 LSB/(deg/s)
            gx_d = gx / 32.8
            gy_d = gy / 32.8
            gz_d = gz / 32.8
            return ax_g, ay_g, az_g, gx_d, gy_d, gz_d
        except Exception:
            return 0.0, 0.0, 0.0, 0.0, 0.0, 0.0


# =============================================================================
# RECOVERY MOSFET DRIVER WITH AUTOMATIC SAFETY CUTOFF
# =============================================================================

class RecoveryMOSFET:
    def __init__(self, pin_num, max_on_ms=3000):
        self.pin = Pin(pin_num, Pin.OUT)
        self.pin.value(0)
        self.max_on_ms = max_on_ms
        self.is_active = False
        self.fired_at_ms = 0

    def deploy(self):
        print("\r\n>>> [RECOVERY] !!! ENERGIZING RECOVERY MOSFET (PARACHUTE DEPLOY) !!! <<<")
        self.pin.value(1)
        self.is_active = True
        self.fired_at_ms = time.ticks_ms()

    def disarm(self):
        if self.is_active:
            print("[RECOVERY] Disarming Recovery MOSFET (Gate LOW).")
        self.pin.value(0)
        self.is_active = False

    def update(self):
        """Call frequently in main loop to enforce automatic safety timeout."""
        if self.is_active:
            if time.ticks_diff(time.ticks_ms(), self.fired_at_ms) >= self.max_on_ms:
                print("[RECOVERY] MOSFET safety cutoff reached (3.0s). De-energizing gate.")
                self.pin.value(0)
                self.is_active = False


# =============================================================================
# HARDWARE INITIALIZATION
# =============================================================================

print("=" * 60)
print("INSPACE POWER STACK PICO - INITIALIZING...")
print("=" * 60)

# 1. E220 LoRa Transceiver on UART 0 (GP0 TX, GP1 RX)
uart_lora = UART(LORA_UART_ID, baudrate=LORA_BAUDRATE, tx=Pin(PIN_LORA_TX), rx=Pin(PIN_LORA_RX))
aux = Pin(PIN_LORA_AUX, Pin.IN, Pin.PULL_UP)
mode = Pin(PIN_LORA_MODE, Pin.OUT)

# Drive M0/M1 LOW for Normal Mode (transparent transmission/reception)
mode.value(0)
time.sleep_ms(100)

# 2. Sensor Stack Pico Link on UART 1 (GP4 TX, GP5 RX)
uart_sensor = UART(SENSOR_UART_ID, baudrate=SENSOR_BAUDRATE, tx=Pin(PIN_SENSOR_TX), rx=Pin(PIN_SENSOR_RX))

# 3. Recovery MOSFET
recovery_mosfet = RecoveryMOSFET(PIN_RECOVERY_MOSFET, max_on_ms=MOSFET_MAX_ON_MS)

# 4. Battery ADCs
adc_vbat = ADC(Pin(PIN_ADC_VBAT))
adc_curr = ADC(Pin(PIN_ADC_IBAT))

# 5. Backup I2C Sensors (Optional)
try:
    i2c_bus = I2C(I2C_ID, scl=Pin(PIN_I2C_SCL), sda=Pin(PIN_I2C_SDA), freq=I2C_FREQ)
    bmp280 = BMP280Driver(i2c_bus, addr=0x76)
    if not bmp280.ok:
        # Check alternate address 0x77
        bmp280 = BMP280Driver(i2c_bus, addr=0x77)
    mpu6050 = MPU6050Driver(i2c_bus, addr=0x68)
except Exception as e:
    print("[I2C] Backup sensor bus init skipped or error:", e)
    bmp280 = None
    mpu6050 = None

def read_battery_voltage():
    raw = adc_vbat.read_u16()
    pin_voltage = (raw / 65535.0) * ADC_VREF
    return pin_voltage * VBAT_DIVIDER_RATIO

def read_battery_current():
    raw = adc_curr.read_u16()
    return (raw / 65535.0) * ADC_VREF


# =============================================================================
# THREAD SYNCHRONIZATION & METRICS
# =============================================================================
uart_sensor_lock = _thread.allocate_lock()

# Shared telemetry & bridge counters
rx_sensor_bytes = 0
tx_lora_bytes = 0
rx_lora_bytes = 0
tx_lora_packets = 0

def send_to_sensor_stack(data):
    """Thread-safe write to Sensor Stack Pico."""
    with uart_sensor_lock:
        uart_sensor.write(data)


# Flight state names for telemetry decoding
STATE_NAMES = {
    0: "BOOT", 1: "SAFE", 2: "PAD_IDLE", 3: "POWERED_ASCENT",
    4: "COAST", 5: "APOGEE", 6: "PAYLOAD_SEPARATION", 7: "DESCENT",
    8: "LANDED"
}

def print_sensor_rx_data(data):
    """Prints sensor stack payload to serial console immediately for validation."""
    if not data:
        return

    # 1. Check if payload is ASCII text (e.g. $S event strings, ACKs)
    try:
        text = data.decode('utf-8')
        if all(32 <= ord(c) < 127 or c in '\r\n\t' for c in text):
            for line in text.splitlines():
                line = line.strip()
                if line:
                    print(">>> [SENSOR STACK RX] ASCII: %s" % line)
            return
    except Exception:
        pass

    # 2. Check if payload contains binary telemetry packet (100 bytes)
    if len(data) >= 36:
        try:
            ts, state, flags, seq, alt, vel, accel, roll, pitch, yaw = struct.unpack('<IBBHffffff', data[:36])
            state_str = STATE_NAMES.get(state, "STATE_%d" % state)
            print(">>> [SENSOR STACK RX] TELEMETRY #%d | Time:%dms | State:%s | Alt:%.2fm | Vel:%.2fm/s | R:%.1f P:%.1f Y:%.1f (%d B)" % (
                seq, ts, state_str, alt, vel, roll, pitch, yaw, len(data)
            ))
            return
        except Exception:
            pass

    # 3. Fallback: Print raw hex bytes
    hex_preview = " ".join(["%02X" % b for b in data[:32]])
    print(">>> [SENSOR STACK RX] RAW (%d B): %s%s" % (
        len(data), hex_preview, "..." if len(data) > 32 else ""
    ))


def print_lora_rx_data(data):
    """Prints LoRa ground station payload to serial console immediately for validation."""
    if not data:
        return
    try:
        text = data.decode('utf-8').strip()
        print("<<< [LORA GROUND RX] CMD: '%s' (%d bytes)" % (text, len(data)))
    except Exception:
        hex_preview = " ".join(["%02X" % b for b in data])
        print("<<< [LORA GROUND RX] RAW (%d bytes): %s" % (len(data), hex_preview))


# =============================================================================
# CORE 1: BACKGROUND SENSOR FUSION, BATTERY ADC & DIAGNOSTIC HEARTBEAT
# =============================================================================

def core1_worker():
    """Core 1 handles ADC battery monitoring, backup sensors, and status heartbeat."""
    print("[Core 1] Background worker started on secondary CPU core!")

    heartbeat_time = time.ticks_ms()
    pwr_time = time.ticks_ms()

    while True:
        now = time.ticks_ms()

        # 1. Enforce MOSFET automatic cutoff (100 Hz)
        recovery_mosfet.update()

        # 2. 5 Hz: Sample Battery & Backup Sensors and stream $PWR to Sensor Stack
        if time.ticks_diff(now, pwr_time) >= 200:
            pwr_time = now
            vbat = read_battery_voltage()
            curr = read_battery_current()

            press, temp, alt = 0.0, 0.0, 0.0
            if bmp280 and bmp280.ok:
                try:
                    press, temp, alt = bmp280.read()
                except Exception:
                    pass

            ax, ay, az, gx, gy, gz = 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
            if mpu6050 and mpu6050.ok:
                try:
                    ax, ay, az, gx, gy, gz = mpu6050.read()
                except Exception:
                    pass

            pwr_msg = "$PWR,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.2f,%.2f\r\n" % (
                vbat, curr, ax, ay, az, gx, gy, gz, press, temp, alt
            )
            try:
                send_to_sensor_stack(pwr_msg.encode())
            except Exception as e:
                print("[Core 1] Error sending $PWR to Sensor Stack:", e)

        # 3. 1 Hz Diagnostic Heartbeat
        if time.ticks_diff(now, heartbeat_time) >= 1000:
            heartbeat_time = now
            vbat_now = read_battery_voltage()
            aux_val = aux.value()
            mosfet_state = "FIRING" if recovery_mosfet.is_active else "IDLE"
            print("[Power Stack 1Hz Heartbeat] Sensor RX: %d B | LoRa TX: %d B (%d pkts) | LoRa RX: %d B | AUX: %s | VBat: %.2fV | MOSFET: %s" % (
                rx_sensor_bytes, tx_lora_bytes, tx_lora_packets, rx_lora_bytes,
                "READY(1)" if aux_val == 1 else "BUSY(0)", vbat_now, mosfet_state
            ))

        time.sleep_ms(10)


# =============================================================================
# CORE 0: REAL-TIME TELEMETRY & COMMAND TRANSCEIVER BRIDGE
# =============================================================================

def core0_main():
    """Core 0 handles real-time UART streaming between Sensor Stack and LoRa."""
    global rx_sensor_bytes, tx_lora_bytes, rx_lora_bytes, tx_lora_packets

    print("[Core 0] Primary transceiver bridge active on Core 0!")
    print("[System] Relaying Telemetry: Sensor Stack (GP4/5) -> LoRa (GP0/1)")
    print("[System] Relaying Commands : LoRa (GP0/1) -> Sensor Stack (GP4/5)")
    print("-" * 60)

    sensor_rx_buf = bytearray()

    while True:
        # ---------------------------------------------------------------------
        # 1. RECEIVE FROM SENSOR STACK (UART1 GP5 RX) -> PRINT & FORWARD TO LORA (UART0 GP0 TX)
        # ---------------------------------------------------------------------
        if uart_sensor.any():
            chunk = uart_sensor.read()
            if chunk:
                rx_sensor_bytes += len(chunk)

                # PRINT TO SERIAL IMMEDIATELY FOR LIVE VALIDATION
                print_sensor_rx_data(chunk)

                # Check for parachute recovery deploy commands
                if b"$DEPLOY,1" in chunk:
                    recovery_mosfet.deploy()
                    chunk = chunk.replace(b"$DEPLOY,1\r\n", b"").replace(b"$DEPLOY,1", b"")
                elif b"$DEPLOY,0" in chunk:
                    recovery_mosfet.disarm()
                    chunk = chunk.replace(b"$DEPLOY,0\r\n", b"").replace(b"$DEPLOY,0", b"")

                if len(chunk) > 0:
                    sensor_rx_buf.extend(chunk)

        # ---------------------------------------------------------------------
        # 2. TRANSMIT TO LORA GROUND STATION
        # ---------------------------------------------------------------------
        if len(sensor_rx_buf) > 0:
            # Check AUX status (wait up to 25ms for E220 transceiver to be ready)
            aux_start = time.ticks_ms()
            while aux.value() == 0 and time.ticks_diff(time.ticks_ms(), aux_start) < 25:
                time.sleep_ms(1)

            # Transmit to LoRa (even if AUX timed out, don't stall permanently!)
            try:
                uart_lora.write(sensor_rx_buf)
                tx_lora_bytes += len(sensor_rx_buf)
                tx_lora_packets += 1
                led.toggle()
                sensor_rx_buf = bytearray()
            except Exception as e:
                print("[Core 0] LoRa TX Error:", e)
                sensor_rx_buf = bytearray()

        # ---------------------------------------------------------------------
        # 3. RECEIVE FROM LORA (UART0 GP1 RX) -> PRINT & FORWARD TO SENSOR STACK (UART1 GP4 TX)
        # ---------------------------------------------------------------------
        if uart_lora.any():
            cmd_chunk = uart_lora.read()
            if cmd_chunk:
                rx_lora_bytes += len(cmd_chunk)

                # PRINT TO SERIAL IMMEDIATELY FOR LIVE VALIDATION
                print_lora_rx_data(cmd_chunk)

                # Forward ground command to Sensor Stack Pico
                send_to_sensor_stack(cmd_chunk)
                led.toggle()

        time.sleep_ms(1)


# =============================================================================
# LAUNCH MULTI-CORE TASKS
# =============================================================================

print("[System] Spawning Core 1 background task...")
_thread.start_new_thread(core1_worker, ())
time.sleep_ms(100)

print("[System] Launching Core 0 real-time bridge...")
core0_main()


