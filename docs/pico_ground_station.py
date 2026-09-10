import machine
import struct
import time

# UART Configuration for Ground Station Pico
UART_ID = 0          # 0 for UART0 (default pins GP0/GP1), 1 for UART1 (pins GP4/GP5 or GP8/GP9)
BAUDRATE = 9600
TX_PIN = 0           # GP0
RX_PIN = 1           # GP1

# E220 Mode Pins (Optional)
# If you connect E220 M0/M1 pins to Ground Station Pico pins, drive them LOW to set Normal Mode
M0_PIN = 2           # GP2
M1_PIN = 3           # GP3

# Initialize Mode Pins (Forces E220 to transparent Mode 0: Normal Mode)
m0 = machine.Pin(M0_PIN, machine.Pin.OUT)
m1 = machine.Pin(M1_PIN, machine.Pin.OUT)
m0.value(0)
m1.value(0)

# Initialize UART0
uart = machine.UART(UART_ID, baudrate=BAUDRATE, tx=machine.Pin(TX_PIN), rx=machine.Pin(RX_PIN))

PACKET_SIZE = 42
STRUCT_FORMAT = '<IBffffffffBBHB'

# State Names mapping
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

print("========================================================")
print("IGNITIA PICO GROUND STATION - MICROPYTHON ACTIVE")
print("Listening for E220 LoRa packets at {} baud...".format(BAUDRATE))
print("Connections: GP1 (RX) <--> E220 TXD, GP0 (TX) <--> E220 RXD")
print("========================================================")

buffer = bytearray()

while True:
    # 1. Read available bytes from UART
    if uart.any():
        raw_data = uart.read()
        if raw_data:
            buffer.extend(raw_data)

    # 2. Process bytes in buffer using sliding window
    while len(buffer) > 0:
        first_byte = buffer[0]
        
        # A. Handle ASCII Event logs (Starting with '$')
        if first_byte == ord('$'):
            newline_idx = buffer.find(b'\n')
            if newline_idx != -1:
                line = buffer[:newline_idx + 1].decode('utf-8', errors='ignore')
                print("[EVENT] {}".format(line.strip()))
                del buffer[:newline_idx + 1]
            else:
                # Wait for the rest of the line to arrive
                break
        
        # B. Handle Binary Telemetry Packets (42 bytes)
        else:
            if len(buffer) < PACKET_SIZE:
                # Wait for a full packet to arrive
                break
                
            # Verify XOR Checksum over first 41 bytes
            calc_checksum = 0
            for i in range(PACKET_SIZE - 1):
                calc_checksum ^= buffer[i]
                
            if calc_checksum == buffer[PACKET_SIZE - 1]:
                # Found valid packet!
                packet_bytes = buffer[:PACKET_SIZE]
                del buffer[:PACKET_SIZE]
                
                # Unpack binary data
                try:
                    data = struct.unpack(STRUCT_FORMAT, packet_bytes)
                    timestamp_ms, state, alt, vel, accel, roll, pitch, yaw, lat, lon, sats, flags, seq, checksum = data
                    
                    state_name = STATE_NAMES.get(state, "UNKNOWN")
                    is_armed = bool(flags & (1 << 0))
                    is_deployed = bool(flags & (1 << 1))
                    has_gps = bool(flags & (1 << 2))
                    
                    print("\n=================== FLIGHT TELEMETRY ===================")
                    print("Seq Num   : {:<5} | Timestamp : {} ms".format(seq, timestamp_ms))
                    print("State     : {:<15} | Armed     : {}".format(state_name, "YES" if is_armed else "NO"))
                    print("Altitude  : {:<7.2f} m | Velocity  : {:.2f} m/s".format(alt, vel))
                    print("G-Force   : {:<7.2f} g".format(accel))
                    print("Attitude  : Roll: {:.1f}°, Pitch: {:.1f}°, Yaw: {:.1f}°".format(roll, pitch, yaw))
                    if has_gps:
                        print("GPS Lock  : Lat: {:.6f}, Lon: {:.6f} (Sats: {})".format(lat, lon, sats))
                    else:
                        print("GPS Lock  : NO FIX")
                    print("========================================================")
                except Exception as e:
                    print("[Error] Failed to unpack packet:", e)
            else:
                # Checksum mismatch, slide window by 1 byte to seek frame sync
                del buffer[0]
                
    time.sleep(0.01)
