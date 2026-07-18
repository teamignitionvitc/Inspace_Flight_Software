#include "hal_spi.h"
#include "config/board_config.h"
#include "pico/stdlib.h"
#include "hardware/spi.h"

void hal_spi_init(void) {
    // Initialize SPI1 at 8 MHz
    spi_init(SD_SPI_INST, 8000000);
    
    // Assign GPIO pins to SPI1 function
    gpio_set_function(PIN_SD_SCK, GPIO_FUNC_SPI);
    gpio_set_function(PIN_SD_MOSI, GPIO_FUNC_SPI);
    gpio_set_function(PIN_SD_MISO, GPIO_FUNC_SPI);
    
    // Configure CS pin as regular GPIO output (high by default)
    gpio_init(PIN_SD_CS);
    gpio_set_dir(PIN_SD_CS, GPIO_OUT);
    gpio_put(PIN_SD_CS, 1);
}

void hal_spi_transfer(const uint8_t *tx_buf, uint8_t *rx_buf, size_t len) {
    // Perform full duplex transfer. If tx_buf is NULL, write 0xFF bytes.
    if (tx_buf && rx_buf) {
        spi_write_read_blocking(SD_SPI_INST, tx_buf, rx_buf, len);
    } else if (tx_buf) {
        spi_write_blocking(SD_SPI_INST, tx_buf, len);
    } else if (rx_buf) {
        spi_read_blocking(SD_SPI_INST, 0xFF, rx_buf, len);
    }
}

void hal_spi_select(void) {
    gpio_put(PIN_SD_CS, 0);
}

void hal_spi_deselect(void) {
    gpio_put(PIN_SD_CS, 1);
}
