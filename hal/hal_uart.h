#ifndef HAL_UART_H
#define HAL_UART_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "hardware/uart.h"

void hal_uart_init(void);
void hal_uart_write(uart_inst_t *uart, const uint8_t *data, size_t len);
void hal_uart_write_string(uart_inst_t *uart, const char *str);
bool hal_uart_has_data(uart_inst_t *uart);
uint8_t hal_uart_read_char(uart_inst_t *uart);

#endif // HAL_UART_H
