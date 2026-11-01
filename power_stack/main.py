"""
=============================================================================
POWER STACK PICO - FLIGHT SOFTWARE (MicroPython)
=============================================================================
Hardware Platform: Raspberry Pi Pico (RP2040)
Firmware Role    : Telemetry Transceiver, Command Bridge, Battery Monitor,
                   Backup Sensor Fusion, and Parachute Deployment MOSFET Driver.

Inter-Pico Wiring (Between Sensor Stack Pico and Power Stack Pico):
  Sensor Stack GP0 (UART0 TX)  -->  Power Stack GP5 (UART1 RX)
  Sensor Stack GP1 (UART0 RX)  <--  Power Stack GP4 (UART1 TX)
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
PIN_SENSOR_TX    = 4      # GP4 (TX) -> Sensor Stack GP1 (RX)
PIN_SENSOR_RX    = 5      # GP5 (RX) <- Sensor Stack GP0 (TX)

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
# MAIN RELAY LOOP (DOWNLINK, UPLINK & SENSOR FUSION)
# =============================================================================

print("[System] Power Stack Bridge Running!")
print("[System] Relaying Telemetry: Sensor Stack (GP4/5) -> LoRa (GP0/1)")
print("[System] Relaying Commands : LoRa (GP0/1) -> Sensor Stack (GP4/5)")
print("-" * 60)

sensor_rx_buf = bytearray()
last_pwr_send_ms = time.ticks_ms()
counter = 0

while True:
    now = time.ticks_ms()

    # 1. Update MOSFET safety cutoff timer
    recovery_mosfet.update()

    # -------------------------------------------------------------------------
    # 2. DOWNLINK RELAY: Read from Sensor Stack (UART1 GP4/5) -> Send to LoRa (UART0 GP0/1)
    # -------------------------------------------------------------------------
    if uart_sensor.any():
        chunk = uart_sensor.read()
        if chunk:
            sensor_rx_buf.extend(chunk)

            # Check if internal deployment command is received from Sensor Stack
            if b"$DEPLOY,1" in sensor_rx_buf:
                recovery_mosfet.deploy()
                # Remove command from buffer so it's not repeatedly triggered
                sensor_rx_buf = sensor_rx_buf.replace(b"$DEPLOY,1\r\n", b"").replace(b"$DEPLOY,1", b"")
            elif b"$DEPLOY,0" in sensor_rx_buf:
                recovery_mosfet.disarm()
                sensor_rx_buf = sensor_rx_buf.replace(b"$DEPLOY,0\r\n", b"").replace(b"$DEPLOY,0", b"")

            # Forward telemetry data to LoRa ground station when E220 is ready
            if len(sensor_rx_buf) > 0:
                # Wait until E220 AUX is HIGH (ready), with 40ms timeout to prevent locking
                aux_start = time.ticks_ms()
                while aux.value() == 0 and time.ticks_diff(time.ticks_ms(), aux_start) < 40:
                    time.sleep_ms(2)

                if aux.value() == 1:
                    # Write buffered telemetry to LoRa module
                    uart_lora.write(sensor_rx_buf)
                    led.toggle()
                    counter += 1
                    sensor_rx_buf = bytearray()
                elif len(sensor_rx_buf) > 512:
                    # Prevent unbounded buffer growth if radio is disconnected
                    sensor_rx_buf = sensor_rx_buf[-256:]

    # -------------------------------------------------------------------------
    # 3. UPLINK RELAY: Read Ground Commands from LoRa (UART0 GP0/1) -> Send to Sensor Stack (UART1 GP4/5)
    # -------------------------------------------------------------------------
    if uart_lora.any():
        cmd_chunk = uart_lora.read()
        if cmd_chunk:
            # Forward command characters directly to Sensor Stack Pico
            uart_sensor.write(cmd_chunk)
            print("[LoRa Uplink] Command received from Ground Station -> Forwarded to Sensor Stack:", cmd_chunk)
            led.toggle()

    # -------------------------------------------------------------------------
    # 4. PERIODIC BACKUP SENSOR & BATTERY TELEMETRY (Every 200ms = 5 Hz)
    # -------------------------------------------------------------------------
    if time.ticks_diff(now, last_pwr_send_ms) >= 200:
        last_pwr_send_ms = now

        # Read battery telemetry
        vbat = read_battery_voltage()
        curr = read_battery_current()

        # Read backup sensors
        press, temp, alt = 0.0, 0.0, 0.0
        if bmp280 and bmp280.ok:
            press, temp, alt = bmp280.read()

        ax, ay, az, gx, gy, gz = 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        if mpu6050 and mpu6050.ok:
            ax, ay, az, gx, gy, gz = mpu6050.read()

        # Format $PWR packet for Sensor Stack ingestion and failover:
        # $PWR,vbat,curr,ax,ay,az,gx,gy,gz,press,temp,alt\r\n
        pwr_msg = "$PWR,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.2f,%.2f\r\n" % (
            vbat, curr, ax, ay, az, gx, gy, gz, press, temp, alt
        )
        uart_sensor.write(pwr_msg.encode())

    # Fast non-blocking loop throttle
    time.sleep_ms(2)
