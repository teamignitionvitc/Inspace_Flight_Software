#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/gpio.h"
#include <stdio.h>

int main(void) {
    // 1. Initialize Pico SDK Standard USB I/O
    stdio_init_all();
    sleep_ms(2000);
    printf("\n=== PICO E32 BOOT-DELAYED ONE-SHOT CONFIGURATOR ===\n");
    printf("GP8 = UART1 TX, GP9 = UART1 RX (INVERTED). E32 M0/M1 must be connected to GND.\n");

    // 2. Configure GP8 (TX) and GP9 (RX)
    gpio_set_function(8, GPIO_FUNC_UART);
    gpio_set_function(9, GPIO_FUNC_UART);
    gpio_set_drive_strength(8, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_slew_rate(8, GPIO_SLEW_RATE_FAST);

    // Force RX inversion since we know it is required
    gpio_set_inover(9, GPIO_OVERRIDE_INVERT);  // Invert RX input
    gpio_set_outover(8, GPIO_OVERRIDE_NORMAL); // Keep TX normal

    // Drive GP15 and GP14 LOW to force E32 Configuration Mode
    gpio_init(15);
    gpio_set_dir(15, GPIO_OUT);
    gpio_put(15, 0);
    gpio_init(14);
    gpio_set_dir(14, GPIO_OUT);
    gpio_put(14, 0);

    // Target configuration: 9600 bps UART, 2.4k Air, 433MHz, 0x0000 address
    uint8_t write_cmd[] = {0xC0, 0x00, 0x00, 0x1A, 0x17, 0x44};
    uint32_t target_baud = 22400; // Physical 9600 baud

    while (true) {
        // Re-initialize UART1
        uart_deinit(uart1);
        uart_init(uart1, target_baud);
        uart_set_hw_flow(uart1, false, false);
        uart_set_format(uart1, 8, 1, UART_PARITY_NONE);

        printf("\nWaiting 1.5s for E32 module to boot and stabilize...\n");
        sleep_ms(1500);

        // Flush E32 automatic boot diagnostics message
        int flushed_bytes = 0;
        while (uart_is_readable(uart1)) {
            uart_getc(uart1);
            flushed_bytes++;
        }
        if (flushed_bytes > 0) {
            printf("Flushed %d bytes of startup/boot diagnostics from E32.\n", flushed_bytes);
        }

        // Send Configuration Write Command
        printf("Sending Configuration Write Command: 0xC0 0x00 0x00 0x1A 0x17 0x44...\n");
        for (int i = 0; i < 6; i++) {
            uart_putc_raw(uart1, write_cmd[i]);
        }

        // Wait for write response (E32 needs time to flash internal EEPROM)
        sleep_ms(100);

        // Read response
        uint8_t response[32];
        int bytes_read = 0;
        uint32_t start_time = to_ms_since_boot(get_absolute_time());

        while (to_ms_since_boot(get_absolute_time()) - start_time < 500 && bytes_read < 32) {
            if (uart_is_readable(uart1)) {
                response[bytes_read++] = uart_getc(uart1);
            }
        }

        // Display and verify response
        if (bytes_read > 0) {
            printf("Received Response (%d bytes): ", bytes_read);
            for (int i = 0; i < bytes_read; i++) {
                printf("0x%02X ", response[i]);
            }
            printf("\n");

            // Look for C0 response in the buffer
            int c0_idx = -1;
            for (int i = 0; i < bytes_read; i++) {
                if (response[i] == 0xC0) {
                    c0_idx = i;
                    break;
                }
            }

            if (c0_idx != -1 && (bytes_read - c0_idx) >= 6) {
                bool success = true;
                for (int i = 0; i < 6; i++) {
                    if (response[c0_idx + i] != write_cmd[i]) {
                        success = false;
                        break;
                    }
                }
                if (success) {
                    printf("\n======================================================\n");
                    printf("[SUCCESS] E32 MODULE CONFIRMED PROGRAMMED SUCCESSFULLY!\n");
                    printf("Verifying written values:\n");
                    printf("Address   : 0x0000\n");
                    printf("UART Speed: 9600 bps\n");
                    printf("Air Rate  : 2.4k bps\n");
                    printf("Frequency : 433.0 MHz\n");
                    printf("======================================================\n");
                    while (true) {
                        sleep_ms(1000);
                    }
                } else {
                    printf("Write mismatch: E32 returned a different configuration.\n");
                }
            }
        } else {
            printf("No response from E32 module. Retrying...\n");
        }

        printf("Waiting 3 seconds before retrying...\n");
        sleep_ms(3000);
    }
}
