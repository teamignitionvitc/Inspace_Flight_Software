#ifndef APOGEE_DETECT_H
#define APOGEE_DETECT_H

#include <stdbool.h>

void apogee_detect_init(void);

// Evaluates telemetry to determine if apogee has been reached.
// Returns true once the apex of the flight is confirmed.
bool apogee_detect_check(float altitude_m, float velocity_ms);

#endif // APOGEE_DETECT_H