#include "apogee_detect.h"
#include "config/mission_config.h"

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
        drop_counter = 0; // Reset drop counter when climbing to a new peak
    } else if (peak_altitude >= RECOVERY_MIN_ALTITUDE_M) {
        // Check if altitude has fallen by APOGEE_FALL_THRESHOLD_M (1.0 meter) below peak
        if (baro_altitude <= (peak_altitude - APOGEE_FALL_THRESHOLD_M)) {
            drop_counter++;
        } else {
            drop_counter = 0;
        }
    }
    
    // Dual apogee trigger condition:
    // 1. 1.0m fall confirmed over APOGEE_CONSECUTIVE_SAMPLES (30ms at 100Hz)
    // OR 2. Kalman negative velocity below -0.5 m/s with safety altitude check
    if ((drop_counter >= APOGEE_CONSECUTIVE_SAMPLES) || 
        (kalman_velocity < APOGEE_VELOCITY_THRESHOLD_MS && peak_altitude >= RECOVERY_MIN_ALTITUDE_M)) {
        apogee_triggered = true;
    }
}

bool apogee_detect_is_triggered(void) {
    return apogee_triggered;
}

float apogee_detect_get_peak(void) {
    return peak_altitude;
}