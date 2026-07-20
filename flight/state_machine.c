#include "state_machine.h"
#include "flight/apogee_detect.h"
#include "flight/recovery.h"
#include "estimation/kalman_filter.h"
#include "config/mission_config.h"
#include "hal/hal_timer.h"
#include <stdio.h>
#include <math.h>

static flight_state_t current_state = STATE_BOOT;
static bool system_armed = false;
static uint32_t launch_time_ms = 0;
static uint32_t state_entry_time_ms = 0;

// Consecutive samples counters
static int launch_samples_count = 0;
static int burnout_samples_count = 0;
static int apogee_samples_count = 0;
static int landed_samples_count = 0;

void state_machine_init(void) {
    current_state = STATE_BOOT;
    system_armed = false;
    launch_time_ms = 0;
    state_entry_time_ms = hal_timer_get_ms();
    
    launch_samples_count = 0;
    burnout_samples_count = 0;
    apogee_samples_count = 0;
    landed_samples_count = 0;
    
    apogee_detect_init();
    recovery_init();
}

flight_state_t state_machine_get_state(void) {
    return current_state;
}

const char* state_machine_get_state_name(flight_state_t state) {
    switch (state) {
        case STATE_BOOT:               return "BOOT";
        case STATE_PAD_IDLE:           return "PAD_IDLE";
        case STATE_POWERED_ASCENT:     return "POWERED_ASCENT";
        case STATE_COAST:              return "COAST";
        case STATE_APOGEE_DETECTED:    return "APOGEE_DETECTED";
        case STATE_PAYLOAD_SEPARATION: return "PAYLOAD_SEPARATION";
        case STATE_DESCENT:            return "DESCENT";
        case STATE_LANDED:             return "LANDED";
        case STATE_SAFE:               return "SAFE";
        default:                       return "UNKNOWN";
    }
}

void state_machine_arm(void) {
    if (current_state == STATE_PAD_IDLE) {
        system_armed = true;
        printf("[FSM] Rocket is ARMED and ready for launch.\n");
    }
}

void state_machine_disarm(void) {
    system_armed = false;
    printf("[FSM] Rocket is DISARMED.\n");
}

bool state_machine_is_armed(void) {
    return system_armed;
}

static void transition_to(flight_state_t new_state) {
    printf("[FSM] Transitioning state: %s -> %s\n", 
           state_machine_get_state_name(current_state), 
           state_machine_get_state_name(new_state));
    current_state = new_state;
    state_entry_time_ms = hal_timer_get_ms();
}

void state_machine_update(const sensor_data_t *sensor_data) {
    uint32_t now = hal_timer_get_ms();
    
    // Read state estimates from Kalman filter
    float est_alt = kalman_get_altitude();
    float est_vel = kalman_get_velocity();
    
    // Extract acceleration from sensor data (primary BNO055 or backup MPU6050)
    float accel_g = 0.0f;
    if (sensor_data->bno055_ok) {
        // BNO linear acceleration is in m/s^2, convert to g (divide by 9.80665)
        accel_g = sensor_data->bno055.accel_z / 9.80665f;
    } else if (sensor_data->mpu6050_ok) {
        // MPU6050 acceleration is already in g
        accel_g = sensor_data->mpu6050.accel_z;
    }

    switch (current_state) {
        case STATE_BOOT:
            printf("[FSM] Boot verification complete. Initializing PAD_IDLE standby.\r\n");
            transition_to(STATE_PAD_IDLE);
            break;
            
        case STATE_PAD_IDLE:
            if (system_armed) {
                // Check for launch (sustained high acceleration)
                if (accel_g >= LAUNCH_ACCEL_THRESHOLD_G) {
                    launch_samples_count++;
                    if (launch_samples_count >= LAUNCH_CONSECUTIVE_SAMPLES) {
                        launch_time_ms = now;
                        printf("[FSM] DETECTED LAUNCH! Accel: %.2f g exceeded threshold %.2f g for %d consecutive samples.\r\n", 
                               accel_g, LAUNCH_ACCEL_THRESHOLD_G, LAUNCH_CONSECUTIVE_SAMPLES);
                        transition_to(STATE_POWERED_ASCENT);
                    }
                } else {
                    launch_samples_count = 0;
                }
            }
            break;
            
        case STATE_POWERED_ASCENT:
            // Check for motor burnout (acceleration drops below threshold)
            if (accel_g < BURNOUT_ACCEL_THRESHOLD_G) {
                burnout_samples_count++;
                if (burnout_samples_count >= BURNOUT_CONSECUTIVE_SAMPLES) {
                    printf("[FSM] DETECTED MOTOR BURNOUT! Accel: %.2f g dropped below threshold %.2f g for %d samples.\r\n", 
                           accel_g, BURNOUT_ACCEL_THRESHOLD_G, BURNOUT_CONSECUTIVE_SAMPLES);
                    transition_to(STATE_COAST);
                }
            } else {
                burnout_samples_count = 0;
            }
            break;
            
        case STATE_COAST:
            // Apogee Detection
            // Check for negative velocity (consecutive samples)
            if (est_vel < APOGEE_VELOCITY_THRESHOLD_MS) {
                apogee_samples_count++;
                if (apogee_samples_count >= APOGEE_CONSECUTIVE_SAMPLES) {
                    // Check altitude safety constraint before deployment
                    if (est_alt >= RECOVERY_MIN_ALTITUDE_M) {
                        printf("[FSM] DETECTED APOGEE (Velocity)! Est Velocity: %.2f m/s fell below threshold %.2f m/s for %d samples. Alt: %.2f m.\r\n", 
                               est_vel, APOGEE_VELOCITY_THRESHOLD_MS, APOGEE_CONSECUTIVE_SAMPLES, est_alt);
                        transition_to(STATE_APOGEE_DETECTED);
                    }
                }
            } else {
                apogee_samples_count = 0;
            }
            
            // Backup Safety Timeout: Force deploy 30s after launch
            if (now - launch_time_ms >= (RECOVERY_SAFETY_TIMEOUT_S * 1000)) {
                printf("[FSM] WARNING: Safety timeout triggered! %d seconds elapsed since launch. Forcing apogee.\r\n", 
                       RECOVERY_SAFETY_TIMEOUT_S);
                transition_to(STATE_APOGEE_DETECTED);
            }
            break;
            
        case STATE_APOGEE_DETECTED:
            // Wait for configured deployment delay (500ms)
            if (now - state_entry_time_ms >= RECOVERY_DEPLOY_DELAY_MS) {
                printf("[FSM] Deployment delay of %d ms completed. Actuating separation.\r\n", 
                       RECOVERY_DEPLOY_DELAY_MS);
                transition_to(STATE_PAYLOAD_SEPARATION);
            }
            break;
            
        case STATE_PAYLOAD_SEPARATION:
            // Actuate the deployment servo
            recovery_deploy_parachute();
            transition_to(STATE_DESCENT);
            break;
            
        case STATE_DESCENT:
            // Check for landing: altitude near ground and velocity near 0
            if (est_alt < LANDED_ALTITUDE_THRESHOLD_M && fabsf(est_vel) < LANDED_VELOCITY_THRESHOLD_MS) {
                landed_samples_count++;
                if (landed_samples_count >= LANDED_CONSECUTIVE_SAMPLES) {
                    printf("[FSM] DETECTED LANDING! Altitude: %.2f m, Velocity: %.2f m/s stabilized for %d samples.\r\n", 
                           est_alt, est_vel, LANDED_CONSECUTIVE_SAMPLES);
                    transition_to(STATE_LANDED);
                }
            } else {
                landed_samples_count = 0;
            }
            break;
            
        case STATE_LANDED:
            // Finalize log writes, disarm recovery actuator
            recovery_disarm();
            printf("[FSM] Recovery disarmed. Transitioning to SAFE standby.\r\n");
            transition_to(STATE_SAFE);
            break;
            
        case STATE_SAFE:
            // Mission accomplished. Standby.
            break;
    }
}