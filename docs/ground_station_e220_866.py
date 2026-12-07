"""
=============================================================================
IGNITIA GROUND STATION - RP2040-ZERO (866.125 MHz)
DUPLEX TELECOMMAND CONTROLLER, HEARTBEAT ACK & SENSOR MONITOR
=============================================================================
Ground Station Pinout (RP2040-Zero):
  UART0 TX  : GP0  -->  E220 RXD
  UART0 RX  : GP1  -->  E220 TXD
  M0 Pin    : GP2  -->  E220 M0
  M1 Pin    : GP3  -->  E220 M1
  AUX Pin   : GP8  <--  E220 AUX (Input, Pull-Up)

Features:
  - Full-Duplex Command Uplink & Delivery Confirmation:
      Every command sent receives an immediate highlighted ACK from the rocket.
  - Initial Armed Mode Compatibility:
      Rocket powers up directly in ARMED Pad Mode (Green).
  - Bidirectional Heartbeat ACK:
      Monitors round-trip latency and rocket battery voltage.
  - Link Auto-Recovery:
      If connection breaks (>6s), re-runs E220 configuration until restored.
  - Raw Numerical Sensor Values:
      Altitude, Velocity, Acceleration, Pressure, Temperature, Roll, Pitch,
      Yaw, GPS, Raw BNO055 & MPU6050, Battery Voltage.
=============================================================================
"""

import time
import sys
import select
import struct
import math
from machine import Pin, UART

print("=" * 75)
print("  IGNITIA GROUND STATION - FULL DUPLEX TELECOMMAND CONTROLLER (866.125 MHz)")
print("  Initial Mode: ARMED & READY | Real-Time Telemetry & Command ACKs")
print("=" * 75)

# Hardware setup (RP2040-Zero)
uart = UART(0, baudrate=9600, tx=Pin(0), rx=Pin(1))
m0 = Pin(2, Pin.OUT)
m1 = Pin(3, Pin.OUT)
aux = Pin(8, Pin.IN, Pin.PULL_UP)

# E220 Configuration Parameters (Exact Match to Power Stack conf.py)
CONFIG = bytes([0x00, 0x00, 0x62, 0x00, 0x10, 0x03])
WRITE_CMD = b'\xC0\x00\x06' + CONFIG
READ_CMD = b'\xC1\x00\x06'
EXPECTED = b'\xC1\x00\x06' + CONFIG


def wait_aux(timeout=5000):
    start = time.ticks_ms()
    while aux.value() == 0:
        if time.ticks_diff(time.ticks_ms(), start) > timeout:
            return False
        time.sleep_ms(5)
    return True


def read_response(timeout=1000):
    response = b""
    start = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), start) < timeout:
        if uart.any():
            data = uart.read()
            if data:
                response += data
                if len(response) >= 9:
                    return response
        time.sleep_ms(10)
    return response


def configure_ground_station_e220():
    print("\n[Ground Station] Configuring E220 (866.125 MHz, CH16, 2.4k air rate)...")

    # 1. Config mode (M0=1, M1=1)
    m0.value(1)
    m1.value(1)
    time.sleep_ms(200)

    if not wait_aux():
        print("WARNING: AUX timeout entering config mode")

    while uart.any():
        uart.read()

    # 2. Write configuration
    uart.write(WRITE_CMD)
    ack = read_response(1000)

    if not wait_aux():
        print("WARNING: AUX timeout after write")

    while uart.any():
        uart.read()

    # 3. Read back & verify
    uart.write(READ_CMD)
    readback = read_response(1000)

    verified = (EXPECTED in readback or EXPECTED in ack)
    if verified:
        print(">>> [Ground Station] E220 CONFIGURATION VERIFIED (866.125 MHz) <<<")
    else:
        print("[Ground Station] Warning: Config mismatch (%s)" % (readback.hex() if readback else "None"))

    # 4. Normal transparent mode (M0=0, M1=0)
    m0.value(0)
    m1.value(0)
    time.sleep_ms(200)

    if not wait_aux():
        print("WARNING: AUX timeout returning to normal mode")

    while uart.any():
        uart.read()

    print("[Ground Station] Normal mode active. Listening for rocket...")
    return verified


# Run boot configuration
configure_ground_station_e220()

# =============================================================================
# TELEMETRY PACKET DECODER & VALUE FORMATTER
# =============================================================================

STATE_NAMES = {
    0: "BOOT",
    1: "PAD_IDLE",
    2: "POWERED_ASCENT",
    3: "COAST",
    4: "APOGEE_DETECTED",
    5: "PAYLOAD_SEPARATION",
    6: "DESCENT",
    7: "LANDED",
    8: "SAFE"
}

# Supported telecommand shortcuts (Duplex command table)
SHORTCUTS = {
    'a': 'a\r\n',                 # ARM ROCKET
    'arm': 'arm\r\n',             # ARM ROCKET
    'd': 'd\r\n',                 # DISARM ROCKET
    'disarm': 'disarm\r\n',       # DISARM ROCKET
    'm': 'm\r\n',                 # PAD MODE
    'pad': 'pad\r\n',             # PAD MODE
    'x': 'x\r\n',                 # SAFE MODE
    'safe': 'safe\r\n',           # SAFE MODE
    'p': 'p\r\n',                 # PING
    'ping': 'ping\r\n',           # PING
    's': 's\r\n',                 # STATUS
    'status': 'status\r\n',       # STATUS
    'c': 'c\r\n',                 # CALIBRATE (ZERO SENSORS)
    'cal': 'cal\r\n',             # CALIBRATE
    'r': 'r\r\n',                 # REBOOT
    'reboot': 'reboot\r\n',       # REBOOT
    'w': 'w\r\n',                 # WIPE CACHE
    'wipe': 'wipe\r\n',           # WIPE CACHE
    'f': 'fire\r\n',               # FIRE RECOVERY PARACHUTE MOSFET (GP2)
    'fire': 'fire\r\n',           # FIRE RECOVERY PARACHUTE MOSFET (GP2)
    'rec': 'deploy\r\n',          # TRIGGER RECOVERY
    'recovery': 'deploy\r\n',     # TRIGGER RECOVERY
    'deploy': 'deploy\r\n',       # FIRE PARACHUTE RECOVERY MOSFET (GP2)
    'disarm_rec': 'disarm_rec\r\n'# DISARM PARACHUTE RECOVERY MOSFET
}

PACKET_FMT = '<IBBH22fBB2s'
PACKET_SIZE = 100

rx_buf = bytearray()
spoll = select.poll()
spoll.register(sys.stdin, select.POLLIN)


def is_valid_telemetry(up):
    ts, state, flags, seq = up[0], up[1], up[2], up[3]
    alt, vel, accel = up[4], up[5], up[6]
    press, temp = up[24], up[25]
    if state > 8 or flags > 15:
        return False
    if math.isnan(alt) or math.isnan(vel) or math.isnan(accel) or math.isnan(press) or math.isnan(temp):
        return False
    if abs(alt) > 50000.0 or abs(vel) > 1000.0 or abs(accel) > 50.0:
        return False
    if press != 0.0 and (press < 30000.0 or press > 125000.0):
        return False
    if temp != 0.0 and (temp < -40.0 or temp > 85.0):
        return False
    return True


def print_telemetry_values(up):
    ts, state, flags, seq = up[0], up[1], up[2], up[3]
    alt, vel, accel, roll, pitch, yaw = up[4:10]
    lat, lon = up[10:12]
    bno_ax, bno_ay, bno_az, bno_gx, bno_gy, bno_gz = up[12:18]
    mpu_ax, mpu_ay, mpu_az, mpu_gx, mpu_gy, mpu_gz = up[18:24]
    press, temp = up[24:26]
    sats = up[26]

    state_str = STATE_NAMES.get(state, "STATE_%d" % state)
    is_armed = bool(flags & 1)
    is_deployed = bool(flags & 2)

    press_hpa = press / 100.0 if press > 1000.0 else press

    print("-" * 75)
    print("[TELEM #%04d] Time: %.2fs | State: %s | Armed: %s | Recovery: %s" % (
        seq, ts / 1000.0, state_str, "YES (READY)" if is_armed else "NO (DISARMED)", "DEPLOYED" if is_deployed else "READY"
    ))
    print("  -> Altitude : %7.2f m     | Velocity : %6.2f m/s   | Accel Z : %5.2f g" % (alt, vel, accel))
    print("  -> Pressure : %7.2f hPa   | Temp     : %6.2f C     | GPS Sats: %d" % (press_hpa, temp, sats))
    print("  -> Angles   : R: %5.1f deg | P: %5.1f deg | Y: %5.1f deg" % (roll, pitch, yaw))
    if sats > 0 or lat != 0.0:
        print("  -> GPS L/L  : Lat: %.6f, Lon: %.6f" % (lat, lon))
    print("  -> Raw BNO  : Accel(%.2f, %.2f, %.2f)g | Gyro(%.1f, %.1f, %.1f)d/s" % (
        bno_ax, bno_ay, bno_az, bno_gx, bno_gy, bno_gz
    ))
    print("  -> Raw MPU  : Accel(%.2f, %.2f, %.2f)g | Gyro(%.1f, %.1f, %.1f)d/s" % (
        mpu_ax, mpu_ay, mpu_az, mpu_gx, mpu_gy, mpu_gz
    ))
    print("-" * 75)


def parse_power_string(line):
    # $PWR,vbat,curr,ax,ay,az,gx,gy,gz,press,temp,alt
    try:
        parts = line.strip().split(',')
        if len(parts) >= 12:
            vbat = float(parts[1])
            curr = float(parts[2])
            press = float(parts[9])
            temp = float(parts[10])
            alt = float(parts[11])
            press_hpa = press / 100.0 if press > 1000.0 else press
            print("[POWER STACK] Battery: %.2f V | Current: %.2f A | Backup Alt: %.2f m | Press: %.1f hPa | Temp: %.1f C" % (
                vbat, curr, alt, press_hpa, temp
            ))
            return True
    except Exception:
        pass
    return False


print("\nAVAILABLE TELECOMMANDS (DUPLEX):")
print("  a      -> ARM Rocket (Launch ready)")
print("  d      -> DISARM Rocket")
print("  m      -> PAD MODE (Zero sensors & calibrate)")
print("  x      -> SAFE MODE")
print("  c      -> CALIBRATE all sensors")
print("  s      -> STATUS report")
print("  p      -> PING rocket")
print("  r         -> REBOOT flight computer")
print("  w         -> WIPE flight cache")
print("  f or fire -> FIRE RECOVERY (Power Stack GP2 + Sensor Stack GP3 + Servo)")
print("  rec       -> TRIGGER RECOVERY (Power Stack GP2 + Sensor Stack GP3 + Servo)")
print("  deploy    -> FIRE RECOVERY (Power Stack GP2 + Sensor Stack GP3 + Servo)")
print("  disarm_rec-> DISARM RECOVERY ACTUATORS")
print("=" * 75)

# Heartbeat & Duplex Command State
ping_seq = 0
last_ping_sent_time = 0
last_rocket_rx_time = time.ticks_ms()
last_gs_reconfig_time = time.ticks_ms()
last_cmd_sent = None
last_cmd_time = 0

while True:
    now = time.ticks_ms()

    # -------------------------------------------------------------------------
    # 1. TRANSMIT PERIODIC HEARTBEAT PING (EVERY 2.0s)
    # -------------------------------------------------------------------------
    if time.ticks_diff(now, last_ping_sent_time) >= 2000:
        last_ping_sent_time = now
        ping_seq += 1
        ping_payload = ("$PING,GS,%d\r\n" % ping_seq).encode()

        t_aux = time.ticks_ms()
        while aux.value() == 0 and time.ticks_diff(time.ticks_ms(), t_aux) < 30:
            time.sleep_ms(1)

        uart.write(ping_payload)

    # -------------------------------------------------------------------------
    # 2. READ INCOMING LORA BYTES
    # -------------------------------------------------------------------------
    if uart.any():
        chunk = uart.read()
        if chunk:
            rx_buf.extend(chunk)

    # -------------------------------------------------------------------------
    # 3. PROCESS BUFFER (DUPLEX COMMAND ACKS & TELEMETRY)
    # -------------------------------------------------------------------------
    while len(rx_buf) > 0:
        # A. Check for ASCII Line starting with '$'
        if rx_buf[0] == ord('$'):
            nl = rx_buf.find(b'\n')
            if nl == -1:
                if len(rx_buf) > 150:
                    rx_buf = rx_buf[1:]
                    continue
                break
            line_bytes = rx_buf[:nl + 1]
            rx_buf = rx_buf[nl + 1:]
            try:
                line = line_bytes.decode('utf-8', 'ignore').strip()
                last_rocket_rx_time = now

                # 1. Heartbeat ACK
                if line.startswith("$ACK,GS,"):
                    rtt = time.ticks_diff(now, last_ping_sent_time)
                    print(">>> [HEARTBEAT ACK] Rocket Connected! %s | RTT: %dms" % (line, rtt))

                # 2. Telecommand ACK from Power Stack or Sensor Stack
                elif line.startswith("$ACK,DEPLOY,"):
                    rtt = time.ticks_diff(now, last_cmd_time) if last_cmd_sent else 0
                    print("\n" + "=" * 75)
                    print(">>> [TELECOMMAND CONFIRMED] %s (RTT: %dms)" % (line, rtt))
                    print("=" * 75 + "\n")
                    last_cmd_sent = None

                elif line.startswith("$PWR,"):
                    if not parse_power_string(line):
                        print(">>> [PWR MSG] %s" % line)

                elif line.startswith("$S,"):
                    parts = line.split(',', 2)
                    ts_val = parts[1] if len(parts) > 1 else "0"
                    event_msg = parts[2] if len(parts) > 2 else line

                    # Check if this is a command confirmation ACK
                    if "ACK:" in event_msg or "NACK:" in event_msg or "ARMED" in event_msg or "DISARMED" in event_msg:
                        rtt = time.ticks_diff(now, last_cmd_time) if last_cmd_sent else 0
                        print("\n" + "=" * 75)
                        print(">>> [TELECOMMAND CONFIRMED] %s | Latency: %dms (Time: %sms)" % (event_msg, rtt, ts_val))
                        print("=" * 75 + "\n")
                        last_cmd_sent = None
                    else:
                        print(">>> [EVENT @ %sms] %s" % (ts_val, event_msg))
                else:
                    print(">>> [EVENT] %s" % line)
            except Exception:
                pass
            continue

        # B. Check for 100-byte Binary Telemetry Packet
        if len(rx_buf) >= PACKET_SIZE:
            try:
                up = struct.unpack(PACKET_FMT, rx_buf[:PACKET_SIZE])
                if is_valid_telemetry(up):
                    rx_buf = rx_buf[PACKET_SIZE:]
                    last_rocket_rx_time = now
                    print_telemetry_values(up)
                    continue
            except Exception:
                pass

        # C. Check if leading bytes are other printable text
        if 32 <= rx_buf[0] < 127:
            nl = rx_buf.find(b'\n')
            if nl != -1 and nl < 64:
                text_line = rx_buf[:nl + 1].decode('utf-8', 'ignore').strip()
                rx_buf = rx_buf[nl + 1:]
                print("<<< [EXTERNAL LORA RX] '%s'" % text_line)
                continue

        rx_buf = rx_buf[1:]

    # -------------------------------------------------------------------------
    # 4. LINK SUPERVISOR: AUTO-RECONFIG IF HEARTBEAT BREAKS (>6s)
    # -------------------------------------------------------------------------
    if time.ticks_diff(now, last_rocket_rx_time) > 6000:
        if time.ticks_diff(now, last_gs_reconfig_time) > 8000:
            last_gs_reconfig_time = now
            print("\n[LINK SUPERVISOR] Connection lost (>6s)! Reconfiguring Ground Station E220 to recover link...")
            configure_ground_station_e220()
            ping_seq += 1
            uart.write(("$PING,GS,%d\r\n" % ping_seq).encode())
            last_ping_sent_time = time.ticks_ms()

    # -------------------------------------------------------------------------
    # 5. SEND DUPLEX TELECOMMANDS (USER KEYBOARD INPUT)
    # -------------------------------------------------------------------------
    if spoll.poll(0):
        cmd_input = sys.stdin.readline().strip()
        if cmd_input:
            cmd_lower = cmd_input.lower()
            if cmd_lower in SHORTCUTS:
                payload = SHORTCUTS[cmd_lower].encode()
                desc = cmd_input.upper()
            else:
                payload = (cmd_input + "\r\n").encode()
                desc = cmd_input

            last_cmd_sent = desc
            last_cmd_time = time.ticks_ms()

            t_aux = time.ticks_ms()
            while aux.value() == 0 and time.ticks_diff(time.ticks_ms(), t_aux) < 50:
                time.sleep_ms(1)

            uart.write(payload)
            print("<<< [CMD TRANSMITTED] '%s' (Waiting for Duplex ACK...)" % desc)

    time.sleep_ms(2)
