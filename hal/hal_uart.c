#include "hal_uart.h"
#include "config/board_config.h"
#include "pico/stdlib.h"
#include "hardware/uart.h"

void hal_uart_init(void) {
    // 1. Initialize UART0 (LoRa telemetry)
    uart_init(LORA_UART_INST, LORA_BAUDRATE);
    gpio_set_function(PIN_LORA_TX, GPIO_FUNC_UART);
    gpio_set_function(PIN_LORA_RX, GPIO_FUNC_UART);
    gpio_set_drive_strength(PIN_LORA_TX, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_slew_rate(PIN_LORA_TX, GPIO_SLEW_RATE_FAST);
    uart_set_hw_flow(LORA_UART_INST, false, false);
    uart_set_format(LORA_UART_INST, 8, 1, UART_PARITY_NONE);

    // 2. Initialize UART1 (GPS)
    uart_init(GPS_UART_INST, GPS_BAUDRATE);
    gpio_set_function(PIN_GPS_TX, GPIO_FUNC_UART);
    gpio_set_function(PIN_GPS_RX, GPIO_FUNC_UART);
    uart_set_hw_flow(GPS_UART_INST, false, false);
    uart_set_format(GPS_UART_INST, 8, 1, UART_PARITY_NONE);
}

void hal_uart_write(uart_inst_t *uart, const uint8_t *data, size_t len) {
    for (size_t i = 0; i < len; i++) {
        uart_putc_raw(uart, data[i]);
    }
}

void hal_uart_write_string(uart_inst_t *uart, const char *str) {
    while (*str) {
        uart_putc_raw(uart, *str++);
    }
}

bool hal_uart_has_data(uart_inst_t *uart) {
    return uart_is_readable(uart);
}

uint8_t hal_uart_read_char(uart_inst_t *uart) {
    return uart_getc(uart);
}
