#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

// ---------------------------------------------------------
// RP2040-Zero Pin Mappings
// ---------------------------------------------------------

// SPI0 (Primary Sensors: IMU, Baro)
#define BOARD_SPI0_PORT         HAL_SPI_PORT_0
#define BOARD_SPI0_SCK_PIN      2
#define BOARD_SPI0_TX_PIN       3  // MOSI
#define BOARD_SPI0_RX_PIN       4  // MISO
#define BOARD_SPI0_BAUD_HZ      1000000

#define BOARD_CS_IMU_PIN        5
#define BOARD_CS_BARO_PIN       6

// SPI1 (SD Card)
#define BOARD_SPI1_PORT         HAL_SPI_PORT_1
#define BOARD_SPI1_SCK_PIN      10
#define BOARD_SPI1_TX_PIN       11
#define BOARD_SPI1_RX_PIN       12
#define BOARD_CS_SD_PIN         13
#define BOARD_SPI1_BAUD_HZ      10000000

// Pyrotechnic Channels
#define BOARD_PYRO_DROGUE_FIRE  14
#define BOARD_PYRO_MAIN_FIRE    15
#define BOARD_PYRO_DROGUE_SENSE 16
#define BOARD_PYRO_MAIN_SENSE   17

// Actuators (PWM)
#define BOARD_SERVO_1_PIN       26
#define BOARD_SERVO_2_PIN       27
#define BOARD_SERVO_3_PIN       28
#define BOARD_SERVO_4_PIN       29

#endif // BOARD_CONFIG_H