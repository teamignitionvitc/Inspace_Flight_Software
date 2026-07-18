#ifndef HAL_SPI_H
#define HAL_SPI_H

#include <stdint.h>
#include <stddef.h>

void hal_spi_init(void);
void hal_spi_transfer(const uint8_t *tx_buf, uint8_t *rx_buf, size_t len);
void hal_spi_select(void);
void hal_spi_deselect(void);

#endif // HAL_SPI_H
