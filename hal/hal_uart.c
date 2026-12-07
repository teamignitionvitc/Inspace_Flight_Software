#include "hal_uart.h"
#include "config/board_config.h"
#include "config/feature_config.h"
#include "pico/stdlib.h"
#include "hardware/uart.h"

void hal_uart_init(void) {
    #if ENABLE_GPS
    // 1. Initialize GPS UART (if enabled)
    uart_init(GPS_UART_INST, GPS_BAUDRATE);
    gpio_set_function(PIN_GPS_TX, GPIO_FUNC_UART);
    gpio_set_function(PIN_GPS_RX, GPIO_FUNC_UART);
    gpio_pull_up(PIN_GPS_RX);
    uart_set_hw_flow(GPS_UART_INST, false, false);
    uart_set_format(GPS_UART_INST, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(GPS_UART_INST, true);
    #endif

    // 2. Initialize UART1 (Dual-Pico Inter-Board Bridge to Power Stack Pico)
    uart_init(INTER_PICO_UART_INST, INTER_PICO_BAUDRATE);
    gpio_set_function(PIN_INTER_PICO_TX, GPIO_FUNC_UART);
    gpio_set_function(PIN_INTER_PICO_RX, GPIO_FUNC_UART);
    gpio_pull_up(PIN_INTER_PICO_TX); // Keep TX line firmly HIGH when idle
    gpio_pull_up(PIN_INTER_PICO_RX); // Keep RX line HIGH when idle
    gpio_set_drive_strength(PIN_INTER_PICO_TX, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_slew_rate(PIN_INTER_PICO_TX, GPIO_SLEW_RATE_FAST);
    uart_set_hw_flow(INTER_PICO_UART_INST, false, false);
    uart_set_format(INTER_PICO_UART_INST, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(INTER_PICO_UART_INST, true);
}

void hal_uart_write(uart_inst_t *uart, const uint8_t *data, size_t len) {
    uart_write_blocking(uart, data, len);
}

void hal_uart_write_string(uart_inst_t *uart, const char *str) {
    size_t len = 0;
    while (str[len]) len++;
    uart_write_blocking(uart, (const uint8_t*)str, len);
}

bool hal_uart_has_data(uart_inst_t *uart) {
    return uart_is_readable(uart);
}

uint8_t hal_uart_read_char(uart_inst_t *uart) {
    return uart_getc(uart);
}
