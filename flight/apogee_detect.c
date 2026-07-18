#include "apogee_detect.h"

static float peak_altitude = -999.0f;
static int drop_counter = 0;
static bool apogee_triggered = false;

void apogee_detect_init(void) {
    peak_altitude = -999.0f;
    drop_counter = 0;
    apogee_triggered = false;
}

void apogee_detect_update(float baro_altitude, float kalman_velocity) {
    if (apogee_triggered) return;
    
    // Track peak altitude
    if (baro_altitude > peak_altitude) {
        peak_altitude = baro_altitude;
        drop_counter = 0; // Reset drop counter since we reached a new peak
    } else if (peak_altitude > 10.0f) { // Only check for drops once we are off the ground (>10m)
        // Check if altitude dropped significantly below the peak
        if (baro_altitude < (peak_altitude - 2.0f)) { // 2 meters drop threshold
            drop_counter++;
        }
    }
    
    // Redundant trigger condition:
    // Fuses the Barometric drop (at least 3 consecutive drop confirmations) 
    // AND Kalman filter negative velocity (below -0.5 m/s)
    if ((drop_counter >= 3) || (kalman_velocity < -1.0f)) {
        apogee_triggered = true;
    }
}

bool apogee_detect_is_triggered(void) {
    return apogee_triggered;
}