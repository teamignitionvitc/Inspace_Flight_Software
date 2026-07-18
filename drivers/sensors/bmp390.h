#ifndef BMP390_H
#define BMP390_H

#include <stdbool.h>

typedef struct {
    float temperature; // in °C
    float pressure;    // in Pa
    float altitude;    // in meters (relative to reference pressure)
} bmp390_data_t;

bool bmp390_init(void);
bool bmp390_read(bmp390_data_t *data);
void bmp390_set_reference_pressure(float p_ref);

#endif // BMP390_H
