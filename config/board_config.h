#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include "hardware/i2c.h"
#include "hardware/spi.h"
#include "hardware/uart.h"
#include "hardware/adc.h"

// I2C Configuration (Sensors: BNO055, BMP390, DS3231)
// GP4 = I2C0 SDA, GP5 = I2C0 SCL
// Set to 100 kHz (Standard Mode) to prevent RP2040-E5 I2C silicon erratum during BNO055 clock stretching
#define SENSORS_I2C_INST     i2c0
#define PIN_I2C_SDA          4
#define PIN_I2C_SCL          5
#define I2C_BAUDRATE         100000 // 100 kHz (BNO055 clock-stretching safe)

// UART1 Configuration: Dual-Pico Inter-Board Link to Power Stack Pico
// Physical Wiring:
//   Sensor Stack Pico GP8 (UART1 TX) -> Power Stack Pico GP5 (UART1 RX)
//   Sensor Stack Pico GP9 (UART1 RX) -> Power Stack Pico GP4 (UART1 TX)
#define INTER_PICO_UART_INST uart1
#define PIN_INTER_PICO_TX    8      // Pico GP8 (UART1 TX) -> Power Stack Pico GP5 (RX)
#define PIN_INTER_PICO_RX    9      // Pico GP9 (UART1 RX) -> Power Stack Pico GP4 (TX)
#define INTER_PICO_BAUDRATE  115200 // High-speed inter-board bridge

// Optional GNSS / GPS Receiver (Disabled by default)
#define GPS_UART_INST        uart0
#define PIN_GPS_TX           0
#define PIN_GPS_RX           1
#define PIN_GPS_PPS          7
#define PIN_GPS_RST          14
#define GPS_BAUDRATE         9600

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
#define PIN_SD_CS            13

// Actuator Pin Definitions
#define PIN_RECOVERY_MOSFET  2      // Recovery Parachute MOSFET Gate (GP2, Active HIGH)
#define PIN_PARACHUTE_SERVO  6      // Parachute Servo on GP6 (PWM3 A)
#define PIN_TVC_SERVO_1      18     // Moved to GP18
#define PIN_TVC_SERVO_2      20     // Moved to GP20

// Onboard / Debug LED Definitions
#define PIN_STATUS_LED       16     // WS2812 PIO Status LED (GP16)

// Device I2C Addresses
#define ADDR_BNO055          0x28
#define ADDR_MPU6050         0x68
#define ADDR_BMP390          0x77
#define ADDR_DS3231          0x68

// Secondary Ambient Sensor I2C Bus (I2C1 on GP6 SDA, GP7 SCL)
#define AMBIENT_I2C_INST     i2c1
#define PIN_AMB_I2C_SDA      6
#define PIN_AMB_I2C_SCL      7

// =============================================================================
// ADC Analog Sensor Inputs (RP2040 12-bit ADC)
// Channel Mapping: Channel = Pin - 26 (0: GP26, 1: GP27, 2: GP28, 3: GP29)
// =============================================================================
#define PIN_ADC_PHOTO        27     // Photodiode on GP27 (Physical Pin 32)
#define ADC_CHAN_PHOTO       1      // ADC Channel 1

#define PIN_ADC_THERMISTOR   28     // Thermistor on GP28 (Physical Pin 34)
#define ADC_CHAN_THERMISTOR  2      // ADC Channel 2

#define PIN_ADC_GUVA         29     // GUVA-S12SD UV Sensor on GP29 (Physical Pin 35)
#define ADC_CHAN_GUVA        3      // ADC Channel 3

// User aliases for convenience:
#define photo                PIN_ADC_PHOTO
#define PIN_PHOTODIODE       PIN_ADC_PHOTO
#define thermistor           PIN_ADC_THERMISTOR
#define GUVA                 PIN_ADC_GUVA
#define PIN_GUVA             PIN_ADC_GUVA


#endif // BOARD_CONFIG_H