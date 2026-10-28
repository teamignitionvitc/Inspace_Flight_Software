#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include "hardware/i2c.h"
#include "hardware/spi.h"
#include "hardware/uart.h"

// I2C Configuration (Sensors: BNO055, BMP390, DS3231)
// GP4 = I2C0 SDA, GP5 = I2C0 SCL
// Set to 100 kHz (Standard Mode) to prevent RP2040-E5 I2C silicon erratum during BNO055 clock stretching
#define SENSORS_I2C_INST     i2c0
#define PIN_I2C_SDA          4
#define PIN_I2C_SCL          5
#define I2C_BAUDRATE         100000 // 100 kHz (BNO055 clock-stretching safe)

// UART0 Configuration (GNSS / GPS Receiver)
// RP2040 Hardware: GP0 = UART0 TX -> GNSS RX, GP1 = UART0 RX -> GNSS TX, GP2 = PPS
#define GPS_UART_INST        uart0
#define PIN_GPS_TX           0      // Pico GP0 (UART0 TX) -> GNSS RX
#define PIN_GPS_RX           1      // Pico GP1 (UART0 RX) -> GNSS TX
#define PIN_GPS_PPS          2      // Pico GP2 -> GNSS PPS
#define PIN_GPS_RST          15     // GNSS Reset pin (High for normal run)
#define GPS_BAUDRATE         9600   // Default baud rate for NMEA GPS

// UART1 Configuration (Dual-Pico Inter-Board Link to Power Stack Pico)
// Schematic: GP8 = RX1_TX2, GP9 = TX1_RX2
#define INTER_PICO_UART_INST uart1
#define PIN_INTER_PICO_TX    8      // Pico GP8 (UART1 TX) -> Power Stack Pico RX
#define PIN_INTER_PICO_RX    9      // Pico GP9 (UART1 RX) -> Power Stack Pico TX
#define INTER_PICO_BAUDRATE  115200 // High-speed inter-board bridge

// Telemetry & Radio aliases (downlink/uplink via Inter-Pico UART to LoRa on Power Stack)
#define DIRECT_LORA_MODULE   0      // LoRa is hosted on Power Stack Pico; 0 = route via inter-pico UART
#define LORA_UART_INST       INTER_PICO_UART_INST
#define PIN_LORA_TX          PIN_INTER_PICO_TX
#define PIN_LORA_RX          PIN_INTER_PICO_RX
#define LORA_BAUDRATE        INTER_PICO_BAUDRATE
#define PIN_LORA_M0          7
#define PIN_LORA_M1          13
#define PIN_LORA_AUX         3      // Unused alias when DIRECT_LORA_MODULE is 0
#define PIN_BUZZER           14     // Acoustic State & Locator Buzzer (GP14, PWM Slice 7 Channel A)


// SPI1 Configuration (SD Card Module)
// GP10 = SPI1 SCK, GP11 = SPI1 TX (MOSI), GP12 = SPI1 RX (MISO), GP13 = CS
#define SD_SPI_INST          spi1
#define PIN_SD_SCK           10
#define PIN_SD_MOSI          11
#define PIN_SD_MISO          12
#define PIN_SD_CS            19

// Actuator Pin Definitions (Reassigned from GP15/GP2/GP3 to avoid pin conflicts)
#define PIN_PARACHUTE_SERVO  6      // Moved to GP6 (PWM3 A) so GP15 is dedicated to I2C1 SCL
#define PIN_TVC_SERVO_1      18     // Moved to GP18
#define PIN_TVC_SERVO_2      20     // Moved to GP20 so GP19 is dedicated to SD_CS

// Onboard / Debug LED Definitions
#define PIN_STATUS_LED       16     // WS2812 PIO Status LED (GP16)
#define PIN_LED_RED          27     // Discrete Debug Red LED
#define PIN_LED_GREEN        28     // Discrete Debug Green LED
#define PIN_LED_BLUE         29     // Discrete Debug Blue LED

// Device I2C Addresses
#define ADDR_BNO055          0x28
#define ADDR_MPU6050         0x68
#define ADDR_BMP390          0x77
#define ADDR_DS3231          0x68

#endif // BOARD_CONFIG_H