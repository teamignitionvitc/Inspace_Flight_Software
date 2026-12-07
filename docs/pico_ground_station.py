    import machine
    import struct
    import time
    import sys
    import select

    # ============================================================
    # UART Configuration - Ground Station Pico
    #
    # Ground Station Wiring:
    #   Pico GP8 (UART1 TX)  -->  E220 RXD
    #   Pico GP9 (UART1 RX)  -->  E220 TXD
    #   Pico GP2             -->  E220 M0  (driven LOW)
    #   Pico GP3             -->  E220 M1  (driven LOW)
    #   Pico 3V3 / VBUS      -->  E220 VCC
    #   Pico GND             -->  E220 GND
    # ============================================================

    UART_ID  = 1
    BAUDRATE = 9600
    TX_PIN   = 8   # GP8 (UART1 TX) -> E220 RXD
    RX_PIN   = 9   # GP9 (UART1 RX) -> E220 TXD

    # E220 Mode Pins - drive both LOW for transparent Normal Mode
    M0_PIN = 2
    M1_PIN = 3
    m0 = machine.Pin(M0_PIN, machine.Pin.OUT)
    m1 = machine.Pin(M1_PIN, machine.Pin.OUT)

    rx_gpio = machine.Pin(RX_PIN, machine.Pin.IN, machine.Pin.PULL_UP)

    uart = machine.UART(
        UART_ID,
        baudrate=BAUDRATE,
        tx=machine.Pin(TX_PIN),
        rx=rx_gpio
    )

    def reset_lora_module():
        """Performs a hardware reset cycle on the local E220/E32 module via M0/M1."""
        m0.value(1)
        m1.value(1)
        time.sleep_ms(100)
        uart.write(b'\xC4\xC4\xC4')
        time.sleep_ms(100)
        while uart.any():
            uart.read()
        m0.value(0)
        m1.value(0)
        time.sleep_ms(200)
        while uart.any():
            uart.read()

    # Perform initial hardware reset to recover from any power-on / break glitch
    reset_lora_module()

    # ============================================================
    # Packet Definition — must exactly match telemetry_packet_t
    # in middleware/ipc.h (__attribute__((packed)), little-endian)
    #
    # Byte layout (98 bytes total):
    #  [0-3]   uint32  timestamp_ms
    #  [4]     uint8   state
    #  [5-36]  float×8 altitude, velocity, accel, roll, pitch, yaw, gps_lat, gps_lon
    #  [37]    uint8   gps_sats
    #  [38-61] float×6 bno_accel_x/y/z, bno_gyro_x/y/z
    #  [62-85] float×6 mpu_accel_x/y/z, mpu_gyro_x/y/z
    #  [86-93] float×2 bmp_press, bmp_temp
    #  [94]    uint8   flags
    #  [95-96] uint16  seq
    #  [97]    uint8   checksum
    # ============================================================

    PACKET_SIZE   = 98
    STRUCT_FORMAT = '<IBffffffffBffffffffffffffBHB'
    #                I = uint32  (4)
    #                 B = uint8   (1)
    #                  ffffffff = 8 floats (32)
    #                          B = uint8   (1)
    #                           ffffffffffffff = 14 floats (56)
    #                                         B = uint8  (1)
    #                                          H = uint16 (2)
    #                                           B = uint8  (1)
    #                Total: 4+1+32+1+56+1+2+1 = 98 bytes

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

    COMMANDS = {
        'm': 'PAD MODE',
        'x': 'SAFE MODE',
        'c': 'CALIBRATE ALL SENSORS',
        'l': 'RESET LORA MODULE',
        'a': 'ARM',
        'd': 'DISARM',
        't': 'SERVO TEST',
        's': 'STATUS',
        'p': 'PING',
        'r': 'REBOOT'
    }

    print("# ========================================================")
    print("#  IGNITIA GROUND STATION - MICROPYTHON (CSV STREAM)")
    print("#  Packet size : {} bytes".format(PACKET_SIZE))
    print("#  UART{}       : {} baud  TX=GP{}  RX=GP{}".format(UART_ID, BAUDRATE, TX_PIN, RX_PIN))
    print("#  Commands    : m=PAD_MODE  x=SAFE_MODE  c=CALIBRATE_ALL  l=LORA_RESET")
    print("#               a=ARM       d=DISARM     s=STATUS         p=PING")
    print("# ========================================================")
    CSV_HEADER = "timestamp_ms,seq,state,armed,altitude_m,velocity_ms,accel_g,roll,pitch,yaw,bmp_press_pa,bmp_temp_c,bno_ax,bno_ay,bno_az,bno_gx,bno_gy,bno_gz,mpu_ax,mpu_ay,mpu_az,mpu_gx,mpu_gy,mpu_gz,gps_lat,gps_lon,gps_sats,flags"
    print(CSV_HEADER)


    buffer = bytearray()

    spoll = select.poll()
    spoll.register(sys.stdin, select.POLLIN)

    while True:

        # --------------------------------------------------------
        # 1. Read incoming bytes from LoRa UART
        # --------------------------------------------------------
        if uart.any():
            raw = uart.read()
            if raw:
                buffer.extend(raw)
                # print("[DEBUG] Received {} bytes (buffer total: {})".format(len(raw), len(buffer)))

        # --------------------------------------------------------
        # 2. Process buffer — sliding window frame sync
        # --------------------------------------------------------
        while len(buffer) > 0:
            first_byte = buffer[0]

            # A. ASCII event line starting with '$'
            if first_byte == ord('$'):
                newline_idx = buffer.find(b'\n')
                if newline_idx == -1:
                    break  # Incomplete — wait for more bytes
                try:
                    line = str(buffer[:newline_idx + 1], 'utf-8').strip()
                except Exception:
                    line = ""
                buffer = buffer[newline_idx + 1:]

                if "In safe Mode" in line:
                    print("In safe Mode")
                elif line.startswith("$S,"):
                    parts = line.split(",", 2)
                    msg = parts[2] if len(parts) > 2 else line
                    print("# [EVENT] {}".format(msg))
                else:
                    print("# [EVENT] {}".format(line))


            # B. Binary telemetry packet
            else:
                if len(buffer) < PACKET_SIZE:
                    break  # Incomplete — wait for more bytes

                # XOR checksum over all bytes except the last
                calc_checksum = 0
                for i in range(PACKET_SIZE - 1):
                    calc_checksum ^= buffer[i]

                if calc_checksum == buffer[PACKET_SIZE - 1]:
                    # Valid packet found
                    packet_bytes = bytes(buffer[:PACKET_SIZE])
                    buffer = buffer[PACKET_SIZE:]

                    try:
                        fields = struct.unpack(STRUCT_FORMAT, packet_bytes)
                        (
                            timestamp_ms, state,
                            altitude, velocity, accel,
                            roll, pitch, yaw,
                            gps_lat, gps_lon,
                            gps_sats,
                            bno_ax, bno_ay, bno_az,
                            bno_gx, bno_gy, bno_gz,
                            mpu_ax, mpu_ay, mpu_az,
                            mpu_gx, mpu_gy, mpu_gz,
                            bmp_press, bmp_temp,
                            flags, seq, checksum
                        ) = fields

                        state_name = STATE_NAMES.get(state, "UNKNOWN")
                        is_armed   = 1 if (flags & (1 << 0)) else 0

                        # Standard CSV row output
                        print("{},{},{},{},{:.2f},{:.2f},{:.2f},{:.2f},{:.2f},{:.2f},{:.1f},{:.2f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.6f},{:.6f},{},{}".format(
                            timestamp_ms, seq, state_name, is_armed,
                            altitude, velocity, accel,
                            roll, pitch, yaw,
                            bmp_press, bmp_temp,
                            bno_ax, bno_ay, bno_az,
                            bno_gx, bno_gy, bno_gz,
                            mpu_ax, mpu_ay, mpu_az,
                            mpu_gx, mpu_gy, mpu_gz,
                            gps_lat, gps_lon, gps_sats,
                            flags
                        ))

                    except Exception as e:
                        print("# [ERROR] Unpack failed: {}".format(e))
                else:
                    # Checksum mismatch — slide 1 byte and try to re-sync
                    buffer = buffer[1:]


        # --------------------------------------------------------
        # 3. Check for commands typed in the terminal
        # --------------------------------------------------------
        if spoll.poll(0):
            cmd_char = sys.stdin.read(1)
            if cmd_char not in ('\r', '\n', ' '):
                if cmd_char in COMMANDS:
                    if cmd_char == 'l':
                        reset_lora_module()
                    payload = cmd_char.encode() + b'\n'
                    # Send 3 rapid bursts with 40ms interval to guarantee delivery over half-duplex RF
                    for _ in range(3):
                        uart.write(payload)
                        time.sleep_ms(40)
                    print("[CMD >>] Sent burst (3x): {} ({})".format(cmd_char, COMMANDS[cmd_char]))

                else:
                    print("[CMD] Unknown: '{}'. Valid: {}".format(
                        cmd_char, '  '.join(["{}={}".format(k, v) for k, v in COMMANDS.items()])
                    ))

        time.sleep(0.01)
