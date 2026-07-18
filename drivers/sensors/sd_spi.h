#ifndef SD_SPI_H
#define SD_SPI_H

#include <stdbool.h>

bool sd_init(void);
bool sd_log_data(const char *filename, const char *line);

#endif // SD_SPI_H
