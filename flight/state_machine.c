#include "state_machine.h"
#include "recovery.h"
#include "apogee_detect.h"
// #include "kalman_filter.h" // Dependency on the estimation layer

static flight_state_t current_state = STATE_BOOT;

void state_machine_init(void) {
    current_state = STATE_INIT;
    recovery_init();
    apogee_detect_init();
    current_state = STATE_PAD_IDLE;
}

void state_machine_update(void) {
    // Example bindings to the Kalman filter estimations
    float current_alt_m = 0.0f; // kalman_get_altitude(NULL);
    float current_vel_ms = 0.0f; // kalman_get_velocity(NULL);

    switch (current_state) {
        case STATE_PAD_IDLE:
            // Auto-transition to ascent if strong upward velocity and altitude gain are detected
            // (In a real system, you would arm the system over telemetry first)
            if (current_vel_ms > 15.0f && current_alt_m > 10.0f) {
                current_state = STATE_POWERED_ASCENT;
            }
            break;
            
        case STATE_POWERED_ASCENT:
            // Motor burnout detection: Waiting for velocity to decrease
            if (current_vel_ms > 50.0f) { // Very simplified check
                current_state = STATE_COAST;
            }
            break;
            
        case STATE_COAST:
            // Monitor momentum until we reach the peak of the trajectory
            if (apogee_detect_check(current_alt_m, current_vel_ms)) {
                current_state = STATE_APOGEE_DETECTED;
                recovery_fire_drogue();
                current_state = STATE_DROGUE_DEPLOYED;
            }
            break;
            
        case STATE_DROGUE_DEPLOYED:
            // Wait to descend to the preset main deployment altitude
            if (current_alt_m <= 300.0f) {
                recovery_fire_main();
                current_state = STATE_MAIN_DEPLOYED;
            }
            break;
            
        default:
            break;
    }
}

flight_state_t state_machine_get_current(void) {
    return current_state;
}