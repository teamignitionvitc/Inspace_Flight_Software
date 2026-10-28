#ifndef BMP390_H
#define BMP390_H

#include <stdbool.h>


typedef struct
{
    float temperature; // °C
    float pressure;    // Pa
    float altitude;    // meters relative to reference pressure

} bmp390_data_t;


// ============================================================
// Initialization
// ============================================================

bool bmp390_init(void);


// ============================================================
// Non-blocking measurement API
// ============================================================
//
// start_measurement()
//     Starts a BMP390 forced conversion.
//     Returns immediately.
//
// data_ready()
//     Checks whether the conversion is complete.
//     Returns immediately.
//
// read()
//     Reads and compensates an already-completed conversion.
//     Does NOT start or wait for a measurement.
//
// update()
//     Complete non-blocking state-machine interface.
//     Returns true when a NEW sample has been produced.
// ============================================================

bool bmp390_start_measurement(void);

bool bmp390_data_ready(void);

bool bmp390_read(bmp390_data_t *data);

bool bmp390_update(bmp390_data_t *data);


// ============================================================
// Pressure reference
// ============================================================

void bmp390_set_reference_pressure(float p_ref);


#endif // BMP390_H