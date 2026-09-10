#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include "hardware/i2c.h"
#include "hardware/spi.h"
#include "hardware/uart.h"

// I2C Configuration (Sensors: BNO055, BMP390, DS3231)
// GP14 = I2C1 SDA, GP15 = I2C1 SCL
#define SENSORS_I2C_INST     i2c1
#define PIN_I2C_SDA          14
#define PIN_I2C_SCL          15
#define I2C_BAUDRATE         400000 // 400 kHz

// UART0 Configuration (LoRa E220-900T22D)
// Pico GP1 = UART0 TX -> E220 RXD
// Pico GP0 = UART0 RX -> E220 TXD
#define LORA_UART_INST       uart0
#define PIN_LORA_TX          1
#define PIN_LORA_RX          0
#define LORA_BAUDRATE        9600   // Standard baud rate for E220 modules
#define PIN_LORA_M0          2      // E220 M0 mode control
#define PIN_LORA_M1          3      // E220 M1 mode control
#define PIN_LORA_AUX         4      // E220 AUX status pin

// UART1 Configuration (GNSS / GPS Receiver)
// Pico GP9 = UART1 TX -> GNSS RX
// Pico GP8 = UART1 RX -> GNSS TX
#define GPS_UART_INST        uart1
#define PIN_GPS_TX           9
#define PIN_GPS_RX           8
#define PIN_GPS_RST          7      // GNSS Reset pin (High for normal run)
#define GPS_BAUDRATE         9600   // Default baud rate for NMEA GPS

// SPI1 Configuration (SD Card Module)
// GP10 = SPI1 SCK, GP11 = SPI1 TX (MOSI), GP12 = SPI1 RX (MISO), GP13 = CS
#define SD_SPI_INST          spi1
#define PIN_SD_SCK           10
#define PIN_SD_MOSI          11
#define PIN_SD_MISO          12
#define PIN_SD_CS            13

// Actuator Pin Definitions (Reassigned from GP15/GP2/GP3 to avoid pin conflicts)
#define PIN_PARACHUTE_SERVO  6      // Moved to GP6 (PWM3 A) so GP15 is dedicated to I2C1 SCL
#define PIN_TVC_SERVO_1      18     // Moved to GP18 so GP2 is dedicated to LoRa M0
#define PIN_TVC_SERVO_2      19     // Moved to GP19 so GP3 is dedicated to LoRa M1

// Onboard LED Definition
#define PIN_STATUS_LED       16

// Device I2C Addresses
#define ADDR_BNO055          0x28
#define ADDR_MPU6050         0x68
#define ADDR_BMP390          0x77
#define ADDR_DS3231          0x68

#endif // BOARD_CONFIG_H