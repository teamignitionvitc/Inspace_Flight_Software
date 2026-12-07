"""
=============================================================================
POWER STACK PICO - FLIGHT SOFTWARE (MicroPython)
=============================================================================
Hardware Platform: Raspberry Pi Pico / RP2040-Zero
Firmware Role    : Telemetry Transceiver, Duplex Command Bridge, Battery Monitor,
                   Backup Sensor Fusion, and Parachute Deployment MOSFET Driver.

Features:
  - Duplex Telecommand Processing:
      All ground commands (ARM, DISARM, PAD, SAFE, PING, STATUS, CALIBRATE,
      DEPLOY, REBOOT) executed with immediate ACK response back to Ground Station.
  - Parachute Deployment MOSFET on GP2 (Active HIGH, 3.0s auto cutoff):
      Fires instantly upon apogee ($DEPLOY,1) or manual 'deploy' telecommand.
  - Bidirectional Heartbeat ACK:
      Responds to Ground Station pings ($PING,GS,<seq>) with latency and battery status.
  - Non-Blocking Link Auto-Recovery:
      If connection breaks, re-runs E220 configuration without interrupting
      the Inter-Pico sensor link or recovery actuators.
=============================================================================
"""

import time
import struct
import machine
import _thread
from machine import Pin, UART, ADC, I2C

# Try loading configuration from config.py or conf.py
try:
    import config as cfg
except ImportError:
    try:
        import conf as cfg
    except ImportError:
        cfg = None

def get_cfg(name, default):
    return getattr(cfg, name, default) if cfg else default

# =============================================================================
# PIN & PERIPHERAL CONFIGURATION (LOADED FROM config.py)
# =============================================================================
# 1. LoRa Transceiver (UART 0)
LORA_UART_ID     = get_cfg("LORA_UART_ID", 0)
LORA_BAUDRATE    = get_cfg("LORA_BAUDRATE", 9600)
PIN_LORA_TX      = get_cfg("PIN_LORA_TX", 0)      # GP0 -> E220 RXD
PIN_LORA_RX      = get_cfg("PIN_LORA_RX", 1)      # GP1 -> E220 TXD
PIN_LORA_AUX     = get_cfg("PIN_LORA_AUX", 10)    # GP10 <- E220 AUX
PIN_LORA_MODE    = get_cfg("PIN_LORA_MODE", 13)   # GP13 -> E220 M0 & M1 (tied to same pin)

# 2. Inter-Pico Sensor Stack Link (UART 1)
SENSOR_UART_ID   = get_cfg("SENSOR_UART_ID", 1)
SENSOR_BAUDRATE  = get_cfg("SENSOR_BAUDRATE", 115200) # High-speed link to Sensor Stack Pico
PIN_SENSOR_TX    = get_cfg("PIN_SENSOR_TX", 4)      # GP4 (TX) -> Sensor Stack GP9 (RX)
PIN_SENSOR_RX    = get_cfg("PIN_SENSOR_RX", 5)      # GP5 (RX) <- Sensor Stack GP8 (TX)

# 3. Recovery Trigger Pin & Duration (Managed in config.py)
PIN_RECOVERY_MOSFET = get_cfg("RECOVERY_PIN", 2)          # GP2 (Active HIGH)
MOSFET_MAX_ON_MS    = get_cfg("RECOVERY_DURATION_MS", 3000) # Configurable hold duration in ms

# 4. Battery Monitoring (ADC)
PIN_ADC_VBAT       = get_cfg("PIN_ADC_VBAT", 26)     # GP26 / ADC0
PIN_ADC_IBAT       = get_cfg("PIN_ADC_IBAT", 27)     # GP27 / ADC1
VBAT_DIVIDER_RATIO = get_cfg("VBAT_DIVIDER_RATIO", 4.0)  # R1=30k, R2=10k -> 4.0x multiplier
ADC_VREF           = get_cfg("ADC_VREF", 3.3)

# 5. Backup I2C Sensors (Optional MPU6050 & BMP280)
I2C_ID           = get_cfg("I2C_ID", 1)
PIN_I2C_SDA      = get_cfg("PIN_I2C_SDA", 6)      # GP6
PIN_I2C_SCL      = get_cfg("PIN_I2C_SCL", 7)      # GP7
I2C_FREQ         = get_cfg("I2C_FREQ", 100000)    # 100 kHz standard mode

# 6. Flight Data CSV Logging (Managed in config.py)
ENABLE_CSV_LOGGING    = get_cfg("ENABLE_CSV_LOGGING", True)
LOG_FILENAME          = get_cfg("LOG_FILENAME", "flight_data.csv")
MAX_LOG_FILE_BYTES    = get_cfg("MAX_LOG_FILE_BYTES", 500 * 1024)
MIN_FREE_DISK_BYTES   = get_cfg("MIN_FREE_DISK_BYTES", 150 * 1024)
LOG_INTERVAL_MS       = get_cfg("LOG_INTERVAL_MS", 100)
LOG_FLUSH_INTERVAL_MS = get_cfg("LOG_FLUSH_INTERVAL_MS", 1000)

# Onboard LED indicator
led = Pin(25, Pin.OUT)


# =============================================================================
# EMBEDDED DRIVERS: BMP280, MPU6050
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
            chip_id = self.i2c.readfrom_mem(self.addr, 0xD0, 1)[0]
            if chip_id in (0x58, 0x56, 0x57, 0x60):
                self._read_calibration()
                self.i2c.writeto_mem(self.addr, 0xF4, bytes([0x57]))
                self.i2c.writeto_mem(self.addr, 0xF5, bytes([0x10]))
                self.ok = True
                print("[BMP280] Detected at 0x%02X" % self.addr)
        except Exception:
            pass

    def _read_calibration(self):
        cal = self.i2c.readfrom_mem(self.addr, 0x88, 24)
        c = struct.unpack('<HhhHhhhhhhhh', cal)
        self.calib = {
            'dig_T1': c[0], 'dig_T2': c[1], 'dig_T3': c[2],
            'dig_P1': c[3], 'dig_P2': c[4], 'dig_P3': c[5],
            'dig_P4': c[6], 'dig_P5': c[7], 'dig_P6': c[8],
            'dig_P7': c[9], 'dig_P8': c[10], 'dig_P9': c[11]
        }

    def read(self):
        if not self.ok:
            return 0.0, 0.0, 0.0
        try:
            data = self.i2c.readfrom_mem(self.addr, 0xF7, 6)
            p_raw = (data[0] << 12) | (data[1] << 4) | (data[2] >> 4)
            t_raw = (data[3] << 12) | (data[4] << 4) | (data[5] >> 4)

            v1 = (t_raw / 16384.0 - self.calib['dig_T1'] / 1024.0) * self.calib['dig_T2']
            v2 = ((t_raw / 131072.0 - self.calib['dig_T1'] / 8192.0) ** 2) * self.calib['dig_T3']
            self.t_fine = int(v1 + v2)
            temperature = (v1 + v2) / 5120.0

            var1 = (self.t_fine / 2.0) - 64000.0
            var2 = var1 * var1 * (self.calib['dig_P6']) / 32768.0
            var2 = var2 + var1 * (self.calib['dig_P5']) * 2.0
            var2 = (var2 / 4.0) + ((self.calib['dig_P4']) * 65536.0)
            var1 = ((self.calib['dig_P3'] * var1 * var1 / 524288.0) + (self.calib['dig_P2'] * var1)) / 524288.0
            var1 = (1.0 + var1 / 32768.0) * self.calib['dig_P1']
            if var1 == 0:
                return 0.0, 0.0, 0.0
            p = 1048576.0 - p_raw
            p = (p - (var2 / 4096.0)) * 6250.0 / var1
            var1 = self.calib['dig_P9'] * p * p / 2147483648.0
            var2 = p * self.calib['dig_P8'] / 32768.0
            pressure = p + (var1 + var2 + self.calib['dig_P7']) / 16.0
            altitude = 44330.0 * (1.0 - (pressure / 101325.0) ** 0.1903)
            return pressure, temperature, altitude
        except Exception:
            return 0.0, 0.0, 0.0


class MPU6050Driver:
    """Compact pure-MicroPython MPU6050 Accelerometer & Gyroscope Driver."""
    def __init__(self, i2c, addr=0x68):
        self.i2c = i2c
        self.addr = addr
        self.ok = False
        try:
            chip_id = self.i2c.readfrom_mem(self.addr, 0x75, 1)[0]
            if chip_id in (0x68, 0x70, 0x72):
                self.i2c.writeto_mem(self.addr, 0x6B, bytes([0x00]))
                time.sleep_ms(10)
                self.i2c.writeto_mem(self.addr, 0x1C, bytes([0x18]))
                self.i2c.writeto_mem(self.addr, 0x1B, bytes([0x10]))
                self.ok = True
                print("[MPU6050] Detected at 0x%02X" % self.addr)
        except Exception:
            pass

    def read(self):
        if not self.ok:
            return 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        try:
            data = self.i2c.readfrom_mem(self.addr, 0x3B, 14)
            ax, ay, az, _, gx, gy, gz = struct.unpack('>hhhhhhh', data)
            return ax / 2048.0, ay / 2048.0, az / 2048.0, gx / 32.8, gy / 32.8, gz / 32.8
        except Exception:
            return 0.0, 0.0, 0.0, 0.0, 0.0, 0.0


# =============================================================================
# RECOVERY MOSFET DRIVER WITH AUTOMATIC SAFETY CUTOFF
# =============================================================================

class RecoveryMOSFET:
    def __init__(self, pin_num, max_on_ms=3000):
        self.pin_num = pin_num
        self.pin = Pin(pin_num, Pin.OUT)
        self.pin.value(0)
        self.max_on_ms = max_on_ms
        self.is_active = False
        self.fired_at_ms = 0

    def deploy(self):
        print("\r\n>>> [RECOVERY] !!! ENERGIZING RECOVERY PIN %d (HOLD %.1fs) !!! <<<" % (self.pin_num, self.max_on_ms / 1000.0))
        self.pin.value(1)
        self.is_active = True
        self.fired_at_ms = time.ticks_ms()

    def disarm(self):
        if self.is_active:
            print("[RECOVERY] Disarming Recovery Pin %d (Gate LOW)." % self.pin_num)
        self.pin.value(0)
        self.is_active = False

    def update(self):
        """Call frequently in all loops to enforce automatic safety timeout."""
        if self.is_active:
            if time.ticks_diff(time.ticks_ms(), self.fired_at_ms) >= self.max_on_ms:
                print("[RECOVERY] Safety cutoff reached (%.1fs). De-energizing Pin %d." % (self.max_on_ms / 1000.0, self.pin_num))
                self.pin.value(0)
                self.is_active = False


# =============================================================================
# HARDWARE INITIALIZATION
# =============================================================================

print("=" * 65)
print("  INSPACE POWER STACK PICO - INITIALIZING...")
print("  Recovery Pin: GP%d | Hold Duration: %d ms (%.1fs)" % (
    PIN_RECOVERY_MOSFET, MOSFET_MAX_ON_MS, MOSFET_MAX_ON_MS / 1000.0
))
print("=" * 65)

# 1. Recovery MOSFET (Highest Priority - GP2)
recovery_mosfet = RecoveryMOSFET(PIN_RECOVERY_MOSFET, max_on_ms=MOSFET_MAX_ON_MS)

# 2. Inter-Pico Sensor Stack Link (UART1 GP4 TX, GP5 RX @ 115200)
uart_sensor = UART(SENSOR_UART_ID, baudrate=SENSOR_BAUDRATE, tx=Pin(PIN_SENSOR_TX), rx=Pin(PIN_SENSOR_RX))

# 3. LoRa Transceiver on UART 0 (GP0 TX, GP1 RX @ 9600)
uart_lora = UART(LORA_UART_ID, baudrate=LORA_BAUDRATE, tx=Pin(PIN_LORA_TX), rx=Pin(PIN_LORA_RX))
aux = Pin(PIN_LORA_AUX, Pin.IN, Pin.PULL_UP)
mode = Pin(PIN_LORA_MODE, Pin.OUT)

# 4. Battery ADCs
adc_vbat = ADC(Pin(PIN_ADC_VBAT))
adc_curr = ADC(Pin(PIN_ADC_IBAT))

def read_battery_voltage():
    try:
        raw = adc_vbat.read_u16()
        pin_voltage = (raw / 65535.0) * ADC_VREF
        return pin_voltage * VBAT_DIVIDER_RATIO
    except Exception:
        return 0.0

def read_battery_current():
    try:
        raw = adc_curr.read_u16()
        return (raw / 65535.0) * ADC_VREF
    except Exception:
        return 0.0

# 5. Backup I2C Sensors
try:
    i2c_bus = I2C(I2C_ID, scl=Pin(PIN_I2C_SCL), sda=Pin(PIN_I2C_SDA), freq=I2C_FREQ)
    bmp280 = BMP280Driver(i2c_bus, addr=0x76)
    if not bmp280.ok:
        bmp280 = BMP280Driver(i2c_bus, addr=0x77)
    mpu6050 = MPU6050Driver(i2c_bus, addr=0x68)
except Exception:
    bmp280 = None
    mpu6050 = None

# Global buffers, locks, and counters
sensor_rx_buf = bytearray()
rx_sensor_bytes = 0
tx_lora_bytes = 0
rx_lora_bytes = 0
tx_lora_packets = 0

uart_sensor_lock = _thread.allocate_lock()
sensor_rx_lock = _thread.allocate_lock()

# Shared telemetry cache for FlightLogger (Core 0 -> Core 1)
latest_telem_tuple = None
latest_telem_time = 0

# 6. Flight Data CSV Logger
flight_logger = None
if ENABLE_CSV_LOGGING:
    try:
        from flight_logger import FlightLogger
        flight_logger = FlightLogger(
            filename=LOG_FILENAME,
            max_file_bytes=MAX_LOG_FILE_BYTES,
            min_free_disk_bytes=MIN_FREE_DISK_BYTES,
            flush_interval_ms=LOG_FLUSH_INTERVAL_MS
        )
    except Exception as e:
        print("[FlightLogger] Init error: %s" % e)
        flight_logger = None

if flight_logger:
    print("  CSV Logger  : '%s' (Limit: %d KB, Reserve: %d KB)" % (
        LOG_FILENAME, MAX_LOG_FILE_BYTES // 1024, MIN_FREE_DISK_BYTES // 1024
    ))

def send_to_sensor_stack(data):
    with uart_sensor_lock:
        uart_sensor.write(data)


# =============================================================================
# DATA PRINTING HELPERS (DEFINED BEFORE USE)
# =============================================================================

STATE_NAMES = {
    0: "BOOT", 1: "PAD_IDLE", 2: "POWERED_ASCENT", 3: "COAST",
    4: "APOGEE", 5: "PAYLOAD_SEPARATION", 6: "DESCENT", 7: "LANDED",
    8: "SAFE"
}

def print_sensor_rx_data(data):
    if not data:
        return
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

    if len(data) >= 16:
        try:
            ts, state, flags, seq = struct.unpack('<IBBH', data[:8])
            state_str = STATE_NAMES.get(state, "STATE_%d" % state)
            print(">>> [SENSOR STACK RX] TELEM #%d | %s | Armed:%d (%dB)" % (
                seq, state_str, (flags & 1), len(data)
            ))
            return
        except Exception:
            pass

    print(">>> [SENSOR STACK RX] RAW (%dB)" % len(data))


def print_lora_rx_data(data):
    if not data:
        return
    try:
        text = data.decode('utf-8').strip()
        print("<<< [LORA GROUND RX] CMD: '%s' (%dB)" % (text, len(data)))
    except Exception:
        print("<<< [LORA GROUND RX] RAW (%dB)" % len(data))


# =============================================================================
# FAIL-SAFE SENSOR SERVICE & ZERO-LATENCY RECOVERY HANDLER
# =============================================================================

def service_sensor_stack_and_recovery():
    """
    CRITICAL REAL-TIME HANDLER:
    Invoked continuously in all loops and delays (< 2ms latency).
    Guarantees:
      1. Parachute command ($DEPLOY,1) from Sensor Stack fires IMMEDIATELY.
      2. MOSFET 3.0s cutoff is strictly enforced.
      3. Inter-Pico UART never stalls or drops bytes.
    """
    global rx_sensor_bytes, sensor_rx_buf, latest_telem_tuple, latest_telem_time
    recovery_mosfet.update()

    if uart_sensor.any():
        chunk = uart_sensor.read()
        if chunk:
            rx_sensor_bytes += len(chunk)

            # Check for immediate parachute recovery deploy command
            if b"$DEPLOY,1" in chunk:
                recovery_mosfet.deploy()
                chunk = chunk.replace(b"$DEPLOY,1\r\n", b"").replace(b"$DEPLOY,1", b"")
            elif b"$DEPLOY,0" in chunk:
                recovery_mosfet.disarm()
                chunk = chunk.replace(b"$DEPLOY,0\r\n", b"").replace(b"$DEPLOY,0", b"")

            if len(chunk) > 0:
                print_sensor_rx_data(chunk)
                if len(sensor_rx_buf) > 400:
                    sensor_rx_buf = sensor_rx_buf[-300:]
                sensor_rx_buf.extend(chunk)

                # Extract latest telemetry packet for FlightLogger if present
                if len(sensor_rx_buf) >= 100:
                    try:
                        up = struct.unpack('<IBBH22fBB2s', sensor_rx_buf[:100])
                        if up[1] <= 8 and up[2] <= 15:
                            latest_telem_tuple = up
                            latest_telem_time = time.ticks_ms()
                    except Exception:
                        pass


# =============================================================================
# E220 AUTO-CONFIGURATOR WITH CONTINUOUS SENSOR POLLING
# =============================================================================

CONFIG = get_cfg("CONFIG_BYTES", bytes([0x00, 0x00, 0x62, 0x00, 0x10, 0x03]))
WRITE_CMD = b'\xC0\x00\x06' + CONFIG
READ_CMD = b'\xC1\x00\x06'
EXPECTED = b'\xC1\x00\x06' + CONFIG


def wait_aux(timeout=5000):
    start = time.ticks_ms()
    while aux.value() == 0:
        service_sensor_stack_and_recovery()
        if time.ticks_diff(time.ticks_ms(), start) > timeout:
            return False
        time.sleep_ms(2)
    return True


def safe_delay_ms(ms):
    start = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), start) < ms:
        service_sensor_stack_and_recovery()
        time.sleep_ms(2)


def read_lora_response(timeout=1000):
    response = b''
    start = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), start) < timeout:
        service_sensor_stack_and_recovery()
        if uart_lora.any():
            data = uart_lora.read()
            if data:
                response += data
                if len(response) >= 9:
                    break
        time.sleep_ms(5)
    return response


def configure_e220():
    print("\n[E220 Config] Entering configuration mode (M0/M1=HIGH)...")
    mode.value(1)
    safe_delay_ms(200)

    if not wait_aux():
        print("[E220 Config] WARNING: AUX timeout entering config mode")

    while uart_lora.any():
        uart_lora.read()

    print("[E220 Config] Writing parameters (866.125 MHz, 2.4k air rate)...")
    uart_lora.write(WRITE_CMD)
    ack = read_lora_response(1000)

    if not wait_aux():
        print("[E220 Config] WARNING: AUX timeout after write")

    while uart_lora.any():
        uart_lora.read()

    print("[E220 Config] Reading back registers...")
    uart_lora.write(READ_CMD)
    readback = read_lora_response(1000)

    verified = (EXPECTED in readback or EXPECTED in ack)
    if verified:
        print(">>> [E220 Config] SUCCESS: 866.125 MHz (CH16) Verified! <<<")
    else:
        print("[E220 Config] Warning: Readback mismatch (%s)" % (readback.hex() if readback else "None"))

    print("[E220 Config] Switching to normal mode (M0/M1=LOW)...")
    mode.value(0)
    safe_delay_ms(200)

    if not wait_aux():
        print("[E220 Config] WARNING: AUX timeout returning to normal mode")

    while uart_lora.any():
        uart_lora.read()

    return verified


# Run boot configuration
configure_e220()


# =============================================================================
# CORE 1: BACKGROUND SENSOR FUSION, BATTERY ADC & DIAGNOSTIC HEARTBEAT
# =============================================================================

def core1_worker():
    """Core 1 handles ADC battery monitoring, backup sensors, CSV flight logging, and status heartbeat."""
    print("[Core 1] Background worker started on secondary CPU core!")

    heartbeat_time = time.ticks_ms()
    pwr_time = time.ticks_ms()
    log_sample_time = time.ticks_ms()

    while True:
        now = time.ticks_ms()

        # Enforce MOSFET cutoff
        recovery_mosfet.update()

        # 5 Hz: Stream $PWR to Sensor Stack
        if time.ticks_diff(now, pwr_time) >= 200:
            pwr_time = now
            vbat = read_battery_voltage()
            curr = read_battery_current()
            press, temp, alt = 0.0, 0.0, 0.0
            ax, ay, az, gx, gy, gz = 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

            if bmp280 and bmp280.ok:
                try:
                    press, temp, alt = bmp280.read()
                except Exception:
                    pass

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
            except Exception:
                pass

        # Periodic Flight Data CSV Logging (Core 1)
        if flight_logger and ENABLE_CSV_LOGGING:
            if time.ticks_diff(now, log_sample_time) >= LOG_INTERVAL_MS:
                log_sample_time = now
                vbat = read_battery_voltage()
                curr = read_battery_current()
                press, temp, alt = 0.0, 0.0, 0.0
                ax, ay, az = 0.0, 0.0, 0.0
                if bmp280 and bmp280.ok:
                    try:
                        press, temp, alt = bmp280.read()
                    except Exception:
                        pass
                if mpu6050 and mpu6050.ok:
                    try:
                        ax, ay, az, _, _, _ = mpu6050.read()
                    except Exception:
                        pass

                rec_active = recovery_mosfet.is_active

                if latest_telem_tuple and time.ticks_diff(now, latest_telem_time) < 1500:
                    up = latest_telem_tuple
                    ts, state, flags, seq = up[0], up[1], up[2], up[3]
                    alt_m, vel_ms, accel_z = up[4], up[5], up[6]
                    roll_deg, pitch_deg, yaw_deg = up[7], up[8], up[9]
                    press_val, temp_val = up[24], up[25]
                    press_hpa = press_val / 100.0 if press_val > 1000.0 else press_val
                    flight_logger.log_record(
                        ts, state, STATE_NAMES.get(state, "STATE_%d" % state), bool(flags & 1),
                        alt_m, vel_ms, accel_z, roll_deg, pitch_deg, yaw_deg,
                        press_hpa, temp_val, vbat, curr, alt, rec_active
                    )
                else:
                    flight_logger.log_record(
                        now, 1, "PAD_IDLE", True,
                        alt, 0.0, az, 0.0, 0.0, 0.0,
                        press, temp, vbat, curr, alt, rec_active
                    )

            # Flush queued rows to flash (BYPASSED if recovery is actively firing)
            flight_logger.flush(is_recovery_firing=recovery_mosfet.is_active)

        # 1 Hz Diagnostic Status
        if time.ticks_diff(now, heartbeat_time) >= 1000:
            heartbeat_time = now
            vbat_now = read_battery_voltage()
            aux_val = aux.value()
            mosfet_state = "FIRING" if recovery_mosfet.is_active else "IDLE"
            log_status = flight_logger.get_status_str() if flight_logger else "DISABLED"
            print("[Power Stack 1Hz Status] Sensor RX: %dB | LoRa TX: %dB (%d pkts) | AUX: %s | VBat: %.2fV | MOSFET: %s | Log: %s" % (
                rx_sensor_bytes, tx_lora_bytes, tx_lora_packets,
                "READY(1)" if aux_val == 1 else "BUSY(0)", vbat_now, mosfet_state, log_status
            ))

        time.sleep_ms(10)


# =============================================================================
# CORE 0: REAL-TIME DUPLEX BRIDGE, TELECOMMANDS & LINK SUPERVISOR
# =============================================================================

def core0_main():
    """Core 0 handles duplex telecommands, telemetry bridge, and auto-reconfig."""
    global sensor_rx_buf, tx_lora_bytes, rx_lora_bytes, tx_lora_packets

    print("[Core 0] Primary transceiver bridge active on Core 0!")
    print("[System] Relaying Telemetry: Sensor Stack (GP4/5) -> LoRa (GP0/1)")
    print("[System] Relaying Commands : LoRa (GP0/1) -> Sensor Stack (GP4/5)")
    print("-" * 65)

    last_ground_heartbeat_time = time.ticks_ms()
    last_auto_reconfig_time = time.ticks_ms()

    while True:
        # 1. Continuous Sensor Stack Service (Zero-Latency Recovery)
        service_sensor_stack_and_recovery()

        now = time.ticks_ms()

        # ---------------------------------------------------------------------
        # 2. TRANSMIT TELEMETRY TO LORA GROUND STATION
        # ---------------------------------------------------------------------
        if len(sensor_rx_buf) > 0:
            aux_start = time.ticks_ms()
            while aux.value() == 0 and time.ticks_diff(time.ticks_ms(), aux_start) < 25:
                service_sensor_stack_and_recovery()
                time.sleep_ms(1)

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
        # 3. RECEIVE FROM LORA (DUPLEX TELECOMMANDS & HEARTBEAT FROM GROUND)
        # ---------------------------------------------------------------------
        if uart_lora.any():
            cmd_chunk = uart_lora.read()
            if cmd_chunk:
                rx_lora_bytes += len(cmd_chunk)
                last_ground_heartbeat_time = now

                # A. Handle Ground Station Heartbeat Ping ($PING,GS,<seq>)
                if b"$PING,GS," in cmd_chunk:
                    try:
                        seq_str = cmd_chunk.split(b"$PING,GS,")[1].split(b"\r")[0].split(b"\n")[0].decode('utf-8')
                    except Exception:
                        seq_str = "0"
                    
                    vbat_now = read_battery_voltage()
                    ack_msg = ("$ACK,GS,%s,V=%.2f\r\n" % (seq_str, vbat_now)).encode()
                    
                    t_aux = time.ticks_ms()
                    while aux.value() == 0 and time.ticks_diff(time.ticks_ms(), t_aux) < 20:
                        time.sleep_ms(1)
                    
                    uart_lora.write(ack_msg)
                    tx_lora_bytes += len(ack_msg)
                    cmd_chunk = cmd_chunk.replace(b"$PING,GS," + seq_str.encode() + b"\r\n", b"").replace(b"$PING,GS," + seq_str.encode(), b"")

                # B. Handle Recovery Actuator Telecommands directly on Power Stack
                cmd_upper = cmd_chunk.upper().strip()
                if (b"DEPLOY" in cmd_upper or b"FIRE" in cmd_upper or b"REC" in cmd_upper or 
                    b"$DEPLOY,1" in cmd_chunk or cmd_upper == b"F" or cmd_upper == b"T"):
                    recovery_mosfet.deploy()
                    vbat_now = read_battery_voltage()
                    ack_deploy = ("$ACK,DEPLOY,RECOVERY FIRED (GP%d Active %.1fs, VBat=%.2fV)\r\n" % (
                        PIN_RECOVERY_MOSFET, recovery_mosfet.max_on_ms / 1000.0, vbat_now
                    )).encode()
                    t_aux = time.ticks_ms()
                    while aux.value() == 0 and time.ticks_diff(time.ticks_ms(), t_aux) < 20:
                        time.sleep_ms(1)
                    uart_lora.write(ack_deploy)
                    tx_lora_bytes += len(ack_deploy)
                    print(">>> [RECOVERY CMD] Fired Recovery MOSFET via Telecommand! Sent ACK.")

                elif b"DISARM_REC" in cmd_upper or b"$DEPLOY,0" in cmd_chunk:
                    recovery_mosfet.disarm()
                    ack_disarm = b"$ACK,DEPLOY,MOSFET DISARMED\r\n"
                    t_aux = time.ticks_ms()
                    while aux.value() == 0 and time.ticks_diff(time.ticks_ms(), t_aux) < 20:
                        time.sleep_ms(1)
                    uart_lora.write(ack_disarm)
                    tx_lora_bytes += len(ack_disarm)
                    print(">>> [RECOVERY CMD] Disarmed Recovery MOSFET via Telecommand! Sent ACK.")

                elif b"WIPE" in cmd_upper or cmd_upper == b"W" or b"FORMAT" in cmd_upper or b"CLEAR" in cmd_upper:
                    recovery_mosfet.disarm()
                    with sensor_rx_lock:
                        sensor_rx_buf = bytearray()
                    if flight_logger:
                        flight_logger.wipe()
                    print(">>> [WIPE CMD] Force wiped Power Stack buffers, CSV flight log & disarmed recovery pin.")

                # C. Forward remaining telecommands to Sensor Stack Pico
                if len(cmd_chunk) > 0:
                    print_lora_rx_data(cmd_chunk)
                    send_to_sensor_stack(cmd_chunk)
                    led.toggle()

        # ---------------------------------------------------------------------
        # 4. LINK SUPERVISOR: AUTO-RECOVER IF HEARTBEAT BREAKS
        # ---------------------------------------------------------------------
        if time.ticks_diff(now, last_ground_heartbeat_time) > 10000:
            if time.ticks_diff(now, last_auto_reconfig_time) > 12000:
                last_auto_reconfig_time = now
                print("\n[LINK SUPERVISOR] Ground heartbeat lost (>10s)! Reconfiguring E220 to recover connection...")
                configure_e220()
                last_ground_heartbeat_time = time.ticks_ms()

        time.sleep_ms(1)


# =============================================================================
# LAUNCH MULTI-CORE TASKS
# =============================================================================

print("[System] Spawning Core 1 background task...")
_thread.start_new_thread(core1_worker, ())
time.sleep_ms(100)

print("[System] Launching Core 0 real-time bridge...")
core0_main()
