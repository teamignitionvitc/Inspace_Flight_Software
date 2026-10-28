#ifndef APOGEE_DETECT_H
#define APOGEE_DETECT_H

#include <stdbool.h>

void apogee_detect_init(void);
void apogee_detect_update(float baro_altitude, float kalman_velocity);
bool apogee_detect_is_triggered(void);
float apogee_detect_get_peak(void);

#endif // APOGEE_DETECT_H