"""
=============================================================================
INSPACE POWER STACK PICO - CONFIGURATION (config.py)
=============================================================================
Hardware: Raspberry Pi Pico / RP2040-Zero
Role    : Hardware pin definitions, recovery timing, and LoRa parameters.
=============================================================================
"""

# =============================================================================
# RECOVERY TRIGGER & MOSFET TIMING CONFIGURATION
# =============================================================================
# GPIO pin connected to the recovery trigger / MOSFET gate on the Power Stack
RECOVERY_PIN = 2  # GP2 (Active HIGH)

# Pulse duration (in milliseconds) that the recovery pin will remain driven HIGH
# Configurable hold time before automatic safety thermal cutoff occurs
RECOVERY_DURATION_MS = 3000  # Default: 3000 ms (3.0 seconds)

# =============================================================================
# E220 LORA TRANSCEIVER PINOUT & RF PARAMETERS
# =============================================================================
LORA_UART_ID   = 0
LORA_BAUDRATE  = 9600
PIN_LORA_TX    = 0     # GP0 -> E220 RXD
PIN_LORA_RX    = 1     # GP1 -> E220 TXD
PIN_LORA_AUX   = 10    # GP10 <- E220 AUX (Input with Pull-Up)
PIN_LORA_MODE  = 13    # GP13 -> E220 M0 and M1 (Tied together)

# E220 Configuration Registers:
# ADDH = 0x00, ADDL = 0x00
# REG0 = 0x62 (9600 baud, 8N1, 2.4k air rate)
# REG1 = 0x00 (200B sub-packet, 22dBm TX)
# REG2 = 0x10 (Channel 16 -> 866.125 MHz)
# REG3 = 0x03 (Transparent mode)
CONFIG_BYTES = bytes([
    0x00,
    0x00,
    0x62,
    0x00,
    0x10,
    0x03
])

# =============================================================================
# INTER-PICO SENSOR STACK BRIDGE (UART 1)
# =============================================================================
SENSOR_UART_ID  = 1
SENSOR_BAUDRATE = 115200 # High-speed link to Sensor Stack Pico
PIN_SENSOR_TX   = 4      # GP4 (TX) -> Sensor Stack GP9 (RX)
PIN_SENSOR_RX   = 5      # GP5 (RX) <- Sensor Stack GP8 (TX)

# =============================================================================
# BATTERY & POWER MONITORING (ADC)
# =============================================================================
PIN_ADC_VBAT       = 26  # GP26 / ADC0
PIN_ADC_IBAT       = 27  # GP27 / ADC1
VBAT_DIVIDER_RATIO = 4.0 # Resistor divider ratio (R1=30k, R2=10k -> 4.0x)
ADC_VREF           = 3.3

# =============================================================================
# BACKUP I2C SENSORS (BMP280 / MPU6050)
# =============================================================================
I2C_ID      = 1
PIN_I2C_SDA = 6   # GP6
PIN_I2C_SCL = 7   # GP7
I2C_FREQ    = 100000 # 100 kHz standard mode

# =============================================================================
# FLIGHT DATA CSV LOGGING CONFIGURATION
# =============================================================================
ENABLE_CSV_LOGGING    = True               # Set to True to enable onboard flight CSV logging
LOG_FILENAME          = "flight_data.csv" # CSV output file in flash filesystem
MAX_LOG_FILE_BYTES    = 500 * 1024         # 500 KB file cap (prevents disk overflow)
MIN_FREE_DISK_BYTES   = 150 * 1024         # 150 KB reserve (stops logging if free space < 150KB)
LOG_INTERVAL_MS       = 100                # 10 Hz sampling rate (100 ms)
LOG_FLUSH_INTERVAL_MS = 1000               # 1 Hz disk flush (reduces flash writes & wear)

