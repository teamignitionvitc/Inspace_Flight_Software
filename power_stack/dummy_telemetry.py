"""
=============================================================================
POWER STACK PICO - STANDALONE DUMMY TRANSCEIVER & RECOVERY TEST (MicroPython)
=============================================================================
Features:
  1. Downlink Telemetry:
     - 1 Hz fire-and-forget simplex transmission over LoRa (UART0 GP0 TX).
     - Transmits standard 100-byte telemetry packet with ALL values set to 0.
     - No acknowledgments expected or sent.

  2. Ground Station Uplink Commands (No RF Acknowledgment):
     - Listens on LoRa (UART0 GP1 RX) for ground commands.
     - Executes commands internally (e.g. state change, arm, deploy parachute).
     - Prints actions to local USB Serial console ONLY (No RF ACK sent).

  3. Recovery Logic (Parachute MOSFET GP15):
     - Highest priority non-blocking execution.
     - Automatically cuts off after 3.0 seconds to prevent thermal overload.
     - Responds to 'deploy' / 'disarm_rec' ground commands and Inter-Pico
       commands ($DEPLOY,1 / $DEPLOY,0).

  4. Inter-Pico Link Testing (UART1 GP4 TX, GP5 RX):
     - Transmits periodic ping on GP4.
     - If GP4 is wired to GP5 (single jumper wire), verifies UART1 loopback.

Hardware Pinout (Power Stack Pico):
  LoRa Transceiver (UART0):
    GP0 (UART0 TX)  -->  E220 RXD
    GP1 (UART0 RX)  -->  E220 TXD
    GP10 (AUX)      <--  E220 AUX (High = Ready)
    GP13 (Mode)     -->  E220 M0 & M1 (Tied together, 0 = Normal Mode)
    3V3 / GND       -->  E220 VCC / GND

  Recovery Actuator:
    GP15            -->  Parachute MOSFET Gate (Active HIGH, 3.0s auto cutoff)

  Inter-Pico Link (UART1):
    GP4 (UART1 TX)  -->  Sensor Stack GP9 RX (or jumper to GP5 for loopback)
    GP5 (UART1 RX)  <--  Sensor Stack GP8 TX (or jumper to GP4 for loopback)
=============================================================================
"""

import time
import struct
from machine import Pin, UART

print("=" * 70)
print("  POWER STACK PICO - STANDALONE DUMMY TEST (NO RF ACKS)")
print("=" * 70)

# 1. Onboard LED
led = Pin(25, Pin.OUT)
led.value(1)

# 2. Recovery MOSFET Gate (GP2, Active HIGH with 3.0s safety cutoff)
PIN_RECOVERY_MOSFET = 2
MOSFET_MAX_ON_MS    = 3000

class RecoveryMOSFET:
    def __init__(self, pin_num, max_on_ms=3000):
        self.pin = Pin(pin_num, Pin.OUT)
        self.pin.value(0)
        self.max_on_ms = max_on_ms
        self.is_active = False
        self.fired_at_ms = 0

    def deploy(self):
        print("\r\n>>> [RECOVERY] !!! ENERGIZING RECOVERY MOSFET (GP%d HIGH) !!! <<<" % PIN_RECOVERY_MOSFET)
        self.pin.value(1)
        self.is_active = True
        self.fired_at_ms = time.ticks_ms()

    def disarm(self):
        if self.is_active:
            print("[RECOVERY] Disarming Recovery MOSFET (Gate GP%d LOW)." % PIN_RECOVERY_MOSFET)
        self.pin.value(0)
        self.is_active = False

    def update(self):
        """Enforces automatic 3.0s safety cutoff. Non-blocking."""
        if self.is_active:
            if time.ticks_diff(time.ticks_ms(), self.fired_at_ms) >= self.max_on_ms:
                print("[RECOVERY] Safety timeout reached (3.0s). De-energizing MOSFET gate.")
                self.pin.value(0)
                self.is_active = False

recovery_mosfet = RecoveryMOSFET(PIN_RECOVERY_MOSFET, max_on_ms=MOSFET_MAX_ON_MS)

# 3. LoRa Transceiver Setup (UART0: GP0 TX, GP1 RX @ 9600 baud)
PIN_LORA_TX   = 0
PIN_LORA_RX   = 1
PIN_LORA_AUX  = 10
PIN_LORA_MODE = 13

mode_pin = Pin(PIN_LORA_MODE, Pin.OUT)
aux_pin = Pin(PIN_LORA_AUX, Pin.IN, Pin.PULL_UP)
uart_lora = UART(0, baudrate=9600, tx=Pin(PIN_LORA_TX), rx=Pin(PIN_LORA_RX))

# --- E220 POWER-ON CONFIGURATION ---
print("[E220 Boot] Configuring to 866.125 MHz (Channel 16)...")
CONFIG = bytes([0x00, 0x00, 0x62, 0x00, 0x10, 0x03])
WRITE_CMD = bytes([0xC0, 0x00, 0x06]) + CONFIG
READ_CMD = bytes([0xC1, 0x00, 0x06])
EXPECTED = bytes([0xC1, 0x00, 0x06]) + CONFIG

# Enter config mode
mode_pin.value(1)
time.sleep_ms(300)
t0 = time.ticks_ms()
while aux_pin.value() == 0 and time.ticks_diff(time.ticks_ms(), t0) < 3000:
    time.sleep_ms(10)

while uart_lora.any():
    uart_lora.read()

uart_lora.write(WRITE_CMD)
time.sleep_ms(300)
resp = uart_lora.read() if uart_lora.any() else b""

while uart_lora.any():
    uart_lora.read()
uart_lora.write(READ_CMD)
time.sleep_ms(300)
readback = uart_lora.read() if uart_lora.any() else b""

if EXPECTED in readback or EXPECTED in resp:
    print(">>> [E220 Boot] Verified: 866.125 MHz (Channel 16), 2.4k air rate <<<")
else:
    print("[E220 Boot] Response:", readback.hex() if readback else "None")

# Return to normal mode
mode_pin.value(0)
time.sleep_ms(300)
t0 = time.ticks_ms()
while aux_pin.value() == 0 and time.ticks_diff(time.ticks_ms(), t0) < 3000:
    time.sleep_ms(10)
while uart_lora.any():
    uart_lora.read()

# 4. Inter-Pico Link Setup (UART1: GP4 TX, GP5 RX @ 115200 baud)
PIN_SENSOR_TX = 4
PIN_SENSOR_RX = 5
uart_interpico = UART(1, baudrate=115200, tx=Pin(PIN_SENSOR_TX), rx=Pin(PIN_SENSOR_RX))

time.sleep_ms(500)

print("[LoRa] UART0 ready on GP0 (TX), GP1 (RX) @ 9600 baud")
print("[Inter-Pico] UART1 ready on GP4 (TX), GP5 (RX) @ 115200 baud")
print("[Recovery] MOSFET ready on GP%d (Default: LOW/OFF)" % PIN_RECOVERY_MOSFET)
print("[LoRa AUX] Status: %s" % ("READY (1)" if aux_pin.value() == 1 else "BUSY (0)"))
print("-" * 70)
print("Telemetry : 1 Hz Simplex Downlink (All values = 0)")
print("Uplink    : Command execution logged to USB console (NO RF ACKs sent)")
print("Commands  : 'm'=PAD  'x'=SAFE  'a'=ARM  'd'=DISARM  'deploy'=FIRE MOSFET")
print("-" * 70)


def make_zero_telemetry_packet(seq=0):
    """
    Constructs a 100-byte telemetry packet matching telemetry_packet_t in middleware/ipc.h
    where ALL flight and sensor values are 0.
    """
    now_ms = time.ticks_ms() & 0xFFFFFFFF
    header = struct.pack('<IBBH', now_ms, 0, 0, seq & 0xFFFF)
    floats = struct.pack('<22f', *([0.0] * 22))
    raw = bytearray(header + floats + b'\x00')  # 8 + 88 + 1 = 97 bytes

    # Calculate XOR checksum
    cs = 0
    for b in raw:
        cs ^= b

    return bytes(raw) + bytes([cs]) + b'\x00\x00'


# State variables
flight_state = "PAD_IDLE"
is_armed = False
seq_num = 0
last_tx_time = time.ticks_ms()
cmd_rx_buf = ""

while True:
    now = time.ticks_ms()

    # -------------------------------------------------------------------------
    # 0. ALWAYS ENFORCE RECOVERY SAFETY TIMEOUT FIRST (HIGHEST PRIORITY)
    # -------------------------------------------------------------------------
    recovery_mosfet.update()

    # -------------------------------------------------------------------------
    # 1. DOWNLINK: TRANSMIT 1 Hz ZERO-TELEMETRY (SIMPLEX, NO ACK)
    # -------------------------------------------------------------------------
    if time.ticks_diff(now, last_tx_time) >= 1000:
        last_tx_time = now
        seq_num += 1

        # Build 100-byte zeroed packet
        pkt = make_zero_telemetry_packet(seq_num)

        # Check AUX (up to 25ms max)
        aux_wait = time.ticks_ms()
        while aux_pin.value() == 0 and time.ticks_diff(time.ticks_ms(), aux_wait) < 25:
            time.sleep_ms(1)

        # Transmit simplex: Pure fire-and-forget
        try:
            uart_lora.write(pkt)
            led.toggle()
            mosfet_str = "FIRING" if recovery_mosfet.is_active else "IDLE"
            print("[TX 1Hz #%04d] 100B ZERO Telemetry -> Alt:0.0m Vel:0.0m/s | State:%s Armed:%s | MOSFET:%s" % (
                seq_num, flight_state, "YES" if is_armed else "NO", mosfet_str
            ))
        except Exception as e:
            print("[LoRa TX Error]:", e)

        # Periodic test probe out GP4
        try:
            uart_interpico.write(b"PING:%d\n" % seq_num)
        except Exception:
            pass

    # -------------------------------------------------------------------------
    # 2. UPLINK: RECEIVE COMMANDS FROM GROUND STATION (NO RF ACK SENT)
    # -------------------------------------------------------------------------
    if uart_lora.any():
        raw_bytes = uart_lora.read()
        if raw_bytes:
            try:
                text = raw_bytes.decode('utf-8', 'ignore')
            except Exception:
                text = ""

            for char in text:
                if char in ('\r', '\n', ';'):
                    cmd = cmd_rx_buf.strip().lower()
                    cmd_rx_buf = ""

                    if not cmd:
                        continue

                    print("\n>>> [GROUND COMMAND RECEIVED] '%s'" % cmd)

                    # Execute command locally (Serial logging only, NO RF ACK)
                    if cmd in ('m', 'pad', 'pad_mode'):
                        flight_state = "PAD_IDLE"
                        print("[CMD EXEC] Flight State switched to PAD_IDLE")

                    elif cmd in ('x', 'safe', 'safe_mode'):
                        if is_armed:
                            print("[CMD BLOCKED] Cannot switch to SAFE while rocket is ARMED. Disarm first!")
                        else:
                            flight_state = "SAFE"
                            print("[CMD EXEC] Flight State switched to SAFE MODE")

                    elif cmd in ('a', 'arm'):
                        is_armed = True
                        print("[CMD EXEC] Rocket ARMED (Launch trigger active)")

                    elif cmd in ('d', 'disarm'):
                        is_armed = False
                        print("[CMD EXEC] Rocket DISARMED")

                    elif cmd in ('p', 'ping'):
                        print("[CMD EXEC] Ping processed")

                    elif cmd in ('c', 'cal', 'calibrate'):
                        print("[CMD EXEC] Calibration request processed")

                    elif cmd in ('s', 'status'):
                        mos_stat = "FIRING" if recovery_mosfet.is_active else "IDLE"
                        print("[CMD EXEC] Status: State=%s | Armed=%s | MOSFET=%s" % (
                            flight_state, "YES" if is_armed else "NO", mos_stat
                        ))

                    elif cmd in ('deploy', 'recovery', 'fire'):
                        # Recovery Command: Energize MOSFET immediately with 3.0s auto cutoff
                        recovery_mosfet.deploy()
                        print("[CMD EXEC] Recovery parachute deployment triggered!")

                    elif cmd in ('disarm_rec', 'disarm_recovery', 'stop_rec'):
                        recovery_mosfet.disarm()
                        print("[CMD EXEC] Recovery MOSFET manually disarmed.")

                    else:
                        print("[CMD EXEC] Unrecognized command: '%s'" % cmd)

                elif 32 <= ord(char) <= 126:
                    if len(cmd_rx_buf) < 32:
                        cmd_rx_buf += char
                    else:
                        cmd_rx_buf = ""

    # -------------------------------------------------------------------------
    # 3. INTER-PICO UART (UART1 GP5 RX) - RECEIVE SENSOR DATA OR DEPLOY COMMANDS
    # -------------------------------------------------------------------------
    if uart_interpico.any():
        pico_data = uart_interpico.read()
        if pico_data:
            # Check for recovery commands from Sensor Stack
            if b"$DEPLOY,1" in pico_data:
                recovery_mosfet.deploy()
                print("[RECOVERY] Parachute deploy triggered via Inter-Pico link!")
            elif b"$DEPLOY,0" in pico_data:
                recovery_mosfet.disarm()
                print("[RECOVERY] Parachute disarmed via Inter-Pico link!")

            try:
                line = pico_data.decode('utf-8').strip()
                if "PING:" in line:
                    print(">>> [INTER-PICO LOOPBACK OK] Wire verified on GP5: '%s'" % line)
                else:
                    print(">>> [INTER-PICO RX] Received on GP5: '%s'" % line)
            except Exception:
                hex_str = " ".join(["%02X" % b for b in pico_data[:16]])
                print(">>> [INTER-PICO RX] Raw bytes (%d B): %s" % (len(pico_data), hex_str))

    time.sleep_ms(2)
