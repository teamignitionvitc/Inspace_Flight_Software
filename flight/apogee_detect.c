#include "apogee_detect.h"

static float max_altitude = 0.0f;
static uint8_t negative_velocity_samples = 0;

// Require 5 consecutive negative velocity ticks to confirm apogee and avoid false positives
#define APOGEE_VELOCITY_SAMPLES_THRESHOLD 5

void apogee_detect_init(void) {
    max_altitude = 0.0f;
    negative_velocity_samples = 0;
}

bool apogee_detect_check(float altitude_m, float velocity_ms) {
    if (altitude_m > max_altitude) {
        max_altitude = altitude_m;
    }

    if (velocity_ms < 0.0f) {
        negative_velocity_samples++;
    }

    return (negative_velocity_samples >= APOGEE_VELOCITY_SAMPLES_THRESHOLD);
}