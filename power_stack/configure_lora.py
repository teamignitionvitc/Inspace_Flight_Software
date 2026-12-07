"""
=============================================================================
EBYTE LORA (E220 / E32) PARAMETER INSPECTOR & CONFIGURATOR (MicroPython)
=============================================================================
Purpose:
  Read, display, and configure the RF parameters (Frequency Channel,
  Air Data Rate, Address, Net ID, Transmission Power) of Ebyte E220 & E32
  modules so that the Power Stack Pico and Ground Station Pico are 100% matched!

Wiring on Pico:
  GP0 (UART0 TX)  -->  E220 / E32 RXD
  GP1 (UART0 RX)  -->  E220 / E32 TXD
  GP10 (AUX)      <--  E220 / E32 AUX (Input with Pull-Up)
  GP13 (Mode)     -->  E220 / E32 M0 and M1 (Tied together to GP13)
  VCC / GND       -->  3V3 / GND
=============================================================================
"""

import time
from machine import Pin, UART

PIN_TX   = 0
PIN_RX   = 1
PIN_AUX  = 10
PIN_MODE = 13  # Connected to both M0 and M1

aux  = Pin(PIN_AUX, Pin.IN, Pin.PULL_UP)
mode = Pin(PIN_MODE, Pin.OUT)

# Configuration mode requires M0=1, M1=1
def enter_config_mode():
    print("[Config] Setting M0=1, M1=1 (Configuration Mode)...")
    mode.value(1)
    time.sleep_ms(150)
    # Wait for AUX HIGH
    t0 = time.ticks_ms()
    while aux.value() == 0 and time.ticks_diff(time.ticks_ms(), t0) < 500:
        time.sleep_ms(10)

def enter_normal_mode():
    print("[Config] Setting M0=0, M1=0 (Normal Transparent Mode)...")
    mode.value(0)
    time.sleep_ms(150)
    t0 = time.ticks_ms()
    while aux.value() == 0 and time.ticks_diff(time.ticks_ms(), t0) < 500:
        time.sleep_ms(10)


# Initialize UART at 9600 (default E220/E32 config baud)
uart = UART(0, baudrate=9600, tx=Pin(PIN_TX), rx=Pin(PIN_RX))

def flush_uart():
    while uart.any():
        uart.read()


def read_parameters():
    enter_config_mode()
    flush_uart()

    # Try reading as E220 first (0xC1 0x00 0x08 -> Read 8 registers starting at 0x00)
    print("\n[Query] Probing module with E220 command (0xC1 0x00 0x08)...")
    uart.write(bytes([0xC1, 0x00, 0x08]))
    time.sleep_ms(100)

    resp = bytearray()
    if uart.any():
        resp = uart.read()

    if len(resp) >= 8 and (resp[0] in (0xC1, 0xC0)):
        print(">>> SUCCESS: Detected E220 Module! <<<")
        parse_e220_params(resp)
        return "E220", resp

    # If no response, try E32 read command (0xC1 0xC1 0xC1)
    flush_uart()
    print("[Query] Probing module with E32 command (0xC1 0xC1 0xC1)...")
    uart.write(bytes([0xC1, 0xC1, 0xC1]))
    time.sleep_ms(100)

    if uart.any():
        resp = uart.read()

    if len(resp) >= 6 and (resp[0] in (0xC0, 0xC2)):
        print(">>> SUCCESS: Detected E32 Module! <<<")
        parse_e32_params(resp)
        return "E32", resp

    print(">>> ERROR: No response from module! Check wiring: <<<")
    print("  - Pico GP0 (TX) -> Module RXD")
    print("  - Pico GP1 (RX) -> Module TXD")
    print("  - Pico GP13 -> Module M0 & M1")
    print("  - Pico GP10 <- Module AUX")
    print("  - Module VCC & GND connected to 3.3V / GND")
    return None, None


def parse_e220_params(data):
    # E220 register layout: [cmd, start, len, ADDH, ADDL, NETID, REG0, REG1, CHAN, REG2, ...]
    print("Raw E220 Response (%d bytes): %s" % (len(data), " ".join(["0x%02X" % b for b in data])))
    if len(data) >= 9 and data[0] == 0xC1:
        addh = data[3]
        addl = data[4]
        netid = data[5]
        reg0 = data[6]
        reg1 = data[7]
        chan = data[8]
    elif len(data) >= 6 and data[0] == 0xC0:
        addh = data[1]
        addl = data[2]
        netid = data[3]
        reg0 = data[4]
        reg1 = data[5]
        chan = data[6] if len(data) > 6 else 0
    else:
        return

    # Parse REG0: UART Baudrate (bits 7-5) & Air Data Rate (bits 2-0)
    baud_code = (reg0 >> 5) & 0x07
    air_code  = reg0 & 0x07
    bauds = {0: 1200, 1: 2400, 2: 4800, 3: 9600, 4: 19200, 5: 38400, 6: 57600, 7: 115200}
    air_rates = {0: "Reserved", 1: "Reserved", 2: "2.4 kbps", 3: "4.8 kbps", 4: "9.6 kbps", 5: "19.2 kbps", 6: "38.4 kbps", 7: "62.5 kbps"}

    # TX Power in REG1 (bits 1-0)
    power_code = reg1 & 0x03
    powers = {0: "22 dBm (160 mW)", 1: "17 dBm (50 mW)", 2: "13 dBm (20 mW)", 3: "10 dBm (10 mW)"}

    print("--------------------------------------------------")
    print("  Module Type      : Ebyte E220 (LLCC68)")
    print("  Address (ADDH:L) : 0x%02X%02X" % (addh, addl))
    print("  Network ID       : 0x%02X" % netid)
    print("  Frequency Channel: %d (0x%02X)" % (chan, chan))
    print("  UART Baud Rate   : %d bps" % bauds.get(baud_code, 9600))
    print("  Air Data Rate    : %s" % air_rates.get(air_code, "Unknown"))
    print("  TX Power         : %s" % powers.get(power_code, "Unknown"))
    print("--------------------------------------------------")


def parse_e32_params(data):
    # E32 layout: [0xC0/0xC2, ADDH, ADDL, SPED, CHAN, OPTION]
    print("Raw E32 Response (%d bytes): %s" % (len(data), " ".join(["0x%02X" % b for b in data])))
    addh = data[1]
    addl = data[2]
    sped = data[3]
    chan = data[4]
    opt  = data[5]

    baud_code = (sped >> 3) & 0x07
    air_code  = sped & 0x07
    bauds = {0: 1200, 1: 2400, 2: 4800, 3: 9600, 4: 19200, 5: 38400, 6: 57600, 7: 115200}
    air_rates = {0: "0.3 kbps", 1: "1.2 kbps", 2: "2.4 kbps", 3: "4.8 kbps", 4: "9.6 kbps", 5: "19.2 kbps"}

    power_code = opt & 0x03
    powers = {0: "20 dBm (100 mW)", 1: "17 dBm (50 mW)", 2: "14 dBm (25 mW)", 3: "10 dBm (10 mW)"}

    print("--------------------------------------------------")
    print("  Module Type      : Ebyte E32 (SX1278)")
    print("  Address (ADDH:L) : 0x%02X%02X" % (addh, addl))
    print("  Frequency Channel: %d (0x%02X) [%.3f MHz]" % (chan, chan, 410.125 + chan))
    print("  UART Baud Rate   : %d bps" % bauds.get(baud_code, 9600))
    print("  Air Data Rate    : %s" % air_rates.get(air_code, "Unknown"))
    print("  TX Power         : %s" % powers.get(power_code, "Unknown"))
    print("--------------------------------------------------")


def configure_standard_e220(chan=23):
    """
    Configures standard reliable parameters on E220:
      - Addr: 0x0000, NetID: 0x00
      - UART: 9600 bps 8N1
      - Air Rate: 2.4 kbps (Max RF Sensitivity and range)
      - Channel: chan (e.g. 23)
      - Power: 22 dBm (Max power)
      - Transparent Transmission
    """
    enter_config_mode()
    flush_uart()
    print("\n[Writing] Configuring E220 with Standard High-Reliability Parameters...")
    # Register 0x00..0x06:
    # 0xC0 (cmd), 0x00 (start reg), 0x07 (len)
    # ADDH=0x00, ADDL=0x00, NETID=0x00, REG0=0x62 (9600 baud, 2.4k air rate),
    # REG1=0x00 (200B subpacket, 22dBm), CHAN=chan, REG2=0x00 (Transparent mode)
    cmd = bytes([0xC0, 0x00, 0x07, 0x00, 0x00, 0x00, 0x62, 0x00, chan & 0xFF, 0x00])
    uart.write(cmd)
    time.sleep_ms(150)
    resp = uart.read() if uart.any() else b""
    print("Write Response: %s" % " ".join(["0x%02X" % b for b in resp]))
    enter_normal_mode()
    print(">>> E220 Configuration Saved to Non-Volatile Flash! <<<")


def configure_standard_e32(chan=23):
    """
    Configures standard reliable parameters on E32:
      - Addr: 0x0000
      - UART: 9600 bps 8N1, Air Rate: 2.4 kbps (SPED = 0x1A)
      - Channel: chan (410.125 + chan MHz)
      - Option: 0x44 (Transparent transmission, 20dBm power, 250ms wakeup)
    """
    enter_config_mode()
    flush_uart()
    print("\n[Writing] Configuring E32 with Standard High-Reliability Parameters...")
    # 0xC0 = Save on power down
    cmd = bytes([0xC0, 0x00, 0x00, 0x1A, chan & 0xFF, 0x44])
    uart.write(cmd)
    time.sleep_ms(150)
    resp = uart.read() if uart.any() else b""
    print("Write Response: %s" % " ".join(["0x%02X" % b for b in resp]))
    enter_normal_mode()
    print(">>> E32 Configuration Saved to Non-Volatile Flash! <<<")


# Interactive Menu
print("=" * 60)
print("  EBYTE LORA CONFIGURATION & RECOVERY UTILITY")
print("=" * 60)

mod_type, raw = read_parameters()
enter_normal_mode()

print("\nOptions:")
print("  1. Run this script again to inspect.")
print("  2. To configure E220: configure_standard_e220(chan=23)")
print("  3. To configure E32 : configure_standard_e32(chan=23)")
print("=" * 60)
