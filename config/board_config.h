#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include "hardware/i2c.h"
#include "hardware/spi.h"
#include "hardware/uart.h"

// I2C Configuration (Sensors)
#define SENSORS_I2C_INST     i2c0
#define PIN_I2C_SDA          0
#define PIN_I2C_SCL          1
#define I2C_BAUDRATE         400000 // 400 kHz

// UART1 Configuration (LoRa Telemetry Radio)
#define LORA_UART_INST       uart1
#define PIN_LORA_TX          8
#define PIN_LORA_RX          9
#define LORA_BAUDRATE        22400   // Adjusted to 22400 to compensate for the 2.33x clock skew on the Pico (outputs 9600 actual baud)

// UART0 Configuration (GPS Receiver)
#define GPS_UART_INST        uart0
#define PIN_GPS_TX           12
#define PIN_GPS_RX           13
#define GPS_BAUDRATE         9600   // Default baud rate for Quectel/NEO-M8M

// SPI1 Configuration (SD Card)
#define SD_SPI_INST          spi1
#define PIN_SD_SCK           10
#define PIN_SD_MOSI          11
#define PIN_SD_MISO          12
#define PIN_SD_CS            13

// Actuator Pin Definitions
#define PIN_PARACHUTE_SERVO  15
#define PIN_TVC_SERVO_1      2
#define PIN_TVC_SERVO_2      3

// Onboard LED Definition (WS2812 RGB on RP2040-Zero)
#define PIN_STATUS_LED       16

// Device I2C Addresses
#define ADDR_BNO055          0x28
#define ADDR_MPU6050         0x69 // AD0 high to avoid conflict with DS3231
#define ADDR_BMP390          0x77
#define ADDR_DS3231          0x68

#endif // BOARD_CONFIG_H