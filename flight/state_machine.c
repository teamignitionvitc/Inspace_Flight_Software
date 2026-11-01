#include "state_machine.h"
#include "flight/apogee_detect.h"
#include "flight/recovery.h"
#include "estimation/kalman_filter.h"
#include "config/mission_config.h"
#include "hal/hal_timer.h"
#include "config/feature_config.h"
#include "core/state_recovery.h"
#include "middleware/sensor_manager.h"
#include <stdio.h>
#include <math.h>

static flight_state_t current_state = STATE_PAD_IDLE;
static bool system_armed = true;
static bool parachute_deployed = false;
static uint32_t launch_time_ms = 0;
static uint32_t state_entry_time_ms = 0;

// Consecutive samples counters
static int launch_samples_count = 0;
static int burnout_samples_count = 0;
static int apogee_samples_count = 0;
static int landed_samples_count = 0;
static int tilt_samples_count = 0;

void state_machine_init(void) {
    current_state = STATE_PAD_IDLE; // Begin from Armed Pad Mode initially
    system_armed = true;            // Armed immediately on power-on
    parachute_deployed = false;
    launch_time_ms = 0;
    state_entry_time_ms = hal_timer_get_ms();
    
    launch_samples_count = 0;
    burnout_samples_count = 0;
    apogee_samples_count = 0;
    landed_samples_count = 0;
    tilt_samples_count = 0;
    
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

bool state_machine_is_in_flight(void) {
    return (current_state >= STATE_POWERED_ASCENT && current_state <= STATE_LANDED);
}

bool state_machine_set_safe_mode(void) {
    if (state_machine_is_in_flight()) {
        #if ENABLE_USB_DEBUG
        printf("[FSM] BLOCKED: Cannot switch to SAFE MODE while in flight or landed!\r\n");
        #endif
        return false;
    }
    if (system_armed) {
        #if ENABLE_USB_DEBUG
        printf("[FSM] BLOCKED: Rocket is ARMED! Disarm before switching to SAFE MODE.\r\n");
        #endif
        return false;
    }
    current_state = STATE_SAFE;
    system_armed = false;
    #if ENABLE_USB_DEBUG
    printf("[FSM] Switched to SAFE MODE (No flight logic running).\r\n");
    #endif
    return true;
}

bool state_machine_set_pad_mode(void) {
    if (state_machine_is_in_flight()) {
        #if ENABLE_USB_DEBUG
        printf("[FSM] BLOCKED: Cannot switch to PAD MODE while in flight!\r\n");
        #endif
        return false;
    }
    current_state = STATE_PAD_IDLE;
    system_armed = false;
    #if ENABLE_USB_DEBUG
    printf("[FSM] Switched to PAD MODE (Flight monitoring active).\r\n");
    #endif
    return true;
}

void state_machine_force_wipe_and_reset(void) {
    current_state = STATE_SAFE;
    system_armed = false;
    parachute_deployed = false;
    launch_time_ms = 0;
    state_entry_time_ms = hal_timer_get_ms();

    launch_samples_count = 0;
    burnout_samples_count = 0;
    apogee_samples_count = 0;
    landed_samples_count = 0;
    tilt_samples_count = 0;

    apogee_detect_init();
    recovery_disarm();

    #if ENABLE_USB_DEBUG
    printf("[FSM] >>> FORCE WIPE: State Machine unconditionally reset to SAFE MODE (Disarmed) <<<\r\n");
    #endif
}

bool state_machine_arm(void) {
    if (current_state == STATE_SAFE) {
        #if ENABLE_USB_DEBUG
        printf("[FSM] BLOCKED: Cannot arm in SAFE MODE. Send 'm' or 'PAD' first.\r\n");
        #endif
        return false;
    }
    if (state_machine_is_in_flight()) {
        #if ENABLE_USB_DEBUG
        printf("[FSM] BLOCKED: Cannot re-arm while in flight!\r\n");
        #endif
        return false;
    }
    if (current_state == STATE_PAD_IDLE) {
        system_armed = true;
        #if ENABLE_USB_DEBUG
        printf("[FSM] Rocket is ARMED and ready for launch.\r\n");
        #endif
        return true;
    }
    return false;
}

bool state_machine_disarm(void) {
    if (state_machine_is_in_flight()) {
        #if ENABLE_USB_DEBUG
        printf("[FSM] BLOCKED: Cannot disarm rocket while in flight or landed!\r\n");
        #endif
        return false;
    }
    system_armed = false;
    #if ENABLE_USB_DEBUG
    printf("[FSM] Rocket is DISARMED.\r\n");
    #endif
    return true;
}

bool state_machine_is_armed(void) {
    return system_armed;
}

void state_machine_restore(flight_state_t state, bool armed, bool apogee, bool deployed) {
    current_state = state;
    system_armed = armed;
    parachute_deployed = deployed;
    state_entry_time_ms = hal_timer_get_ms();

    #if ENABLE_USB_DEBUG
    printf("[FSM] >>> RESTORED IN-FLIGHT STATE: %s | Armed: %s | Parachute Deployed: %s <<<\r\n",
           state_machine_get_state_name(current_state),
           system_armed ? "YES" : "NO",
           parachute_deployed ? "YES" : "NO");
    #endif

    // Re-engage parachute deployment servo if it was already deployed
    if (deployed || state >= STATE_PAYLOAD_SEPARATION) {
        parachute_deployed = true;
        recovery_deploy_parachute();
    }
}

bool state_machine_is_parachute_deployed(void) {
    return parachute_deployed;
}

static void transition_to(flight_state_t new_state) {
    #if ENABLE_USB_DEBUG
    printf("[FSM] Transitioning state: %s -> %s\r\n", 
           state_machine_get_state_name(current_state), 
           state_machine_get_state_name(new_state));
    #endif
    current_state = new_state;
    state_entry_time_ms = hal_timer_get_ms();
}

static bool check_emergency_orientation(const sensor_data_t *sensor_data, uint32_t now, float cur_alt, float est_vel) {
    if (sensor_data->bno055_ok) {
        // Calculate tilt deviation angle from vertical upright orientation
        float tilt_deg = sqrtf(sensor_data->bno055.roll * sensor_data->bno055.roll + 
                               sensor_data->bno055.pitch * sensor_data->bno055.pitch);
        if (tilt_deg >= EMERGENCY_TILT_LIMIT_DEG) {
            tilt_samples_count++;
            if (tilt_samples_count >= EMERGENCY_TILT_CONSECUTIVE_SAMPLES) {
                printf("\r\n!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\r\n");
                printf("[FSM] !!! EMERGENCY TILT ABORT TRIGGERED (BNO055) !!!\r\n");
                printf("[FSM] Tilt: %.1f deg >= Limit: %.1f deg (Roll: %.1f, Pitch: %.1f)\r\n", 
                       tilt_deg, EMERGENCY_TILT_LIMIT_DEG, sensor_data->bno055.roll, sensor_data->bno055.pitch);
                printf("[FSM] Uncontrolled attitude detected! Deploying parachute immediately!\r\n");
                printf("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\r\n\r\n");

                parachute_deployed = true;
                recovery_deploy_parachute();
                transition_to(STATE_PAYLOAD_SEPARATION);

                #if ENABLE_STATE_RECOVERY
                flight_recovery_record_t rec = {
                    .magic = FLASH_RECOVERY_MAGIC,
                    .version = FLASH_RECOVERY_VERSION,
                    .sequence = 0,
                    .state = (uint8_t)STATE_PAYLOAD_SEPARATION,
                    .armed = (uint8_t)system_armed,
                    .apogee_detected = 1,
                    .parachute_deployed = 1,
                    .ground_alt_ref = sensor_manager_get_ground_ref(),
                    .last_altitude = cur_alt,
                    .max_altitude = cur_alt,
                    .last_velocity = est_vel,
                    .flight_time_ms = now - launch_time_ms,
                    .timestamp_ms = now,
                    .crc32 = 0
                };
                state_recovery_save(&rec);
                #endif

                tilt_samples_count = 0;
                return true;
            }
        } else {
            tilt_samples_count = 0;
        }
    }
    return false;
}


void state_machine_update(const sensor_data_t *sensor_data) {
    if (current_state == STATE_SAFE) {
        return; // No flight logic is running in SAFE MODE
    }

    uint32_t now = hal_timer_get_ms();
    
    // Read state estimates from Kalman filter
    float est_alt = kalman_get_altitude();
    float est_vel = kalman_get_velocity();
    
    // Read current relative altitude from BMP390 (or Kalman fallback)
    float cur_alt = 0.0f;
    if (sensor_data->bmp390_ok && !isnan(sensor_data->bmp390.altitude) && !isinf(sensor_data->bmp390.altitude)) {
        cur_alt = sensor_data->bmp390.altitude;
    } else {
        cur_alt = est_alt;
    }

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
            // Allow state transition if primary baro or primary IMU is OK, or after short timeout
            if (sensor_data->bmp390_ok || sensor_data->bno055_ok || (now - state_entry_time_ms > 3000)) {
                printf("[FSM] Boot verification complete. Transitioning to SAFE mode.\r\n");
                transition_to(STATE_SAFE);
            } else {

                // Rate-limit this message to 1Hz to avoid flooding the console
                static uint32_t last_boot_print = 0;
                if (now - last_boot_print >= 1000) {
                    last_boot_print = now;
                    printf("[FSM] Waiting for sensors: BMP390=%s BNO055=%s\r\n",
                           sensor_data->bmp390_ok ? "OK" : "FAIL",
                           sensor_data->bno055_ok ? "OK" : "FAIL");
                }
            }
            break;
            
        case STATE_PAD_IDLE:
            if (system_armed) {
                // Dual-trigger launch detection: Acceleration OR 1.5m altitude climb
                bool accel_trigger = (accel_g >= LAUNCH_ACCEL_THRESHOLD_G);
                bool climb_trigger = (cur_alt >= LAUNCH_ALTITUDE_CLIMB_M);

                if (accel_trigger || climb_trigger) {
                    launch_samples_count++;
                    if (launch_samples_count >= LAUNCH_CONSECUTIVE_SAMPLES) {
                        launch_time_ms = now;
                        printf("\r\n=======================================================\r\n");
                        if (accel_trigger && climb_trigger) {
                            printf("[FSM] DETECTED LAUNCH (Accel + Climb)! Accel: %.2fg | Climb: %.2fm\r\n", 
                                   accel_g, cur_alt);
                        } else if (accel_trigger) {
                            printf("[FSM] DETECTED LAUNCH (Acceleration)! Accel: %.2fg >= %.2fg threshold (Climb: %.2fm)\r\n", 
                                   accel_g, LAUNCH_ACCEL_THRESHOLD_G, cur_alt);
                        } else {
                            printf("[FSM] DETECTED LAUNCH (Altitude Climb)! Climb: %.2fm >= %.2fm threshold (Accel: %.2fg)\r\n", 
                                   cur_alt, LAUNCH_ALTITUDE_CLIMB_M, accel_g);
                        }
                        printf("=======================================================\r\n\r\n");
                        transition_to(STATE_POWERED_ASCENT);
                    }
                } else {
                    launch_samples_count = 0;
                }
            }
            break;
            
        case STATE_POWERED_ASCENT:
            // Emergency attitude/tilt check: abort on radical deviation
            if (check_emergency_orientation(sensor_data, now, cur_alt, est_vel)) {
                break;
            }

            // Continuously track peak altitude during powered flight
            apogee_detect_update(cur_alt, est_vel);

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
            // Emergency attitude/tilt check: abort on radical deviation
            if (check_emergency_orientation(sensor_data, now, cur_alt, est_vel)) {
                break;
            }

            // Apogee Detection: Track peak and check for 1.0m fall from peak altitude
            apogee_detect_update(cur_alt, est_vel);

            if (apogee_detect_is_triggered()) {
                float peak = apogee_detect_get_peak();
                float drop = peak - cur_alt;
                printf("\r\n=======================================================\r\n");
                printf("[FSM] DETECTED APOGEE (1.0m Fall Triggered)! Peak Alt: %.2fm | Current Alt: %.2fm (Drop: %.2fm)\r\n");
                printf("[FSM] >>> FIRING RECOVERY PARACHUTE & POWER STACK PIN 2 MOSFET IMMEDIATELY! <<<\r\n");
                printf("=======================================================\r\n\r\n");
                parachute_deployed = true;
                recovery_deploy_parachute();
                transition_to(STATE_APOGEE_DETECTED);
            }
            // Backup velocity check (if Kalman enabled)
            else if (est_vel < APOGEE_VELOCITY_THRESHOLD_MS && cur_alt >= RECOVERY_MIN_ALTITUDE_M) {
                apogee_samples_count++;
                if (apogee_samples_count >= APOGEE_CONSECUTIVE_SAMPLES) {
                    printf("[FSM] DETECTED APOGEE (Velocity)! Est Velocity: %.2f m/s fell below threshold %.2f m/s. Alt: %.2f m.\r\n", 
                           est_vel, APOGEE_VELOCITY_THRESHOLD_MS, cur_alt);
                    printf("[FSM] >>> FIRING RECOVERY PARACHUTE & POWER STACK PIN 2 MOSFET IMMEDIATELY! <<<\r\n");
                    parachute_deployed = true;
                    recovery_deploy_parachute();
                    transition_to(STATE_APOGEE_DETECTED);
                }
            } else {
                apogee_samples_count = 0;
            }
            
            // Backup Safety Timeout: Force deploy 30s after launch
            if (current_state == STATE_COAST && (now - launch_time_ms >= (RECOVERY_SAFETY_TIMEOUT_S * 1000))) {
                printf("[FSM] WARNING: Safety timeout triggered! %d seconds elapsed since launch. Forcing apogee.\r\n", 
                       RECOVERY_SAFETY_TIMEOUT_S);
                parachute_deployed = true;
                recovery_deploy_parachute();
                transition_to(STATE_APOGEE_DETECTED);
            }
            break;
            
        case STATE_APOGEE_DETECTED:
            if (!parachute_deployed) {
                parachute_deployed = true;
                recovery_deploy_parachute();
            }
            #if RECOVERY_DEPLOY_DELAY_MS > 0
            if (now - state_entry_time_ms >= RECOVERY_DEPLOY_DELAY_MS) {
                transition_to(STATE_PAYLOAD_SEPARATION);
            }
            #else
            transition_to(STATE_PAYLOAD_SEPARATION);
            #endif
            break;
            
        case STATE_PAYLOAD_SEPARATION:
            if (!parachute_deployed) {
                parachute_deployed = true;
                recovery_deploy_parachute();
            }
            transition_to(STATE_DESCENT);
            break;
            
        case STATE_DESCENT:
            // Check for landing: altitude returned close to where it started (+/- 2m of pad) and velocity near zero
            {
                // Both barometric altitude and Kalman estimate must agree that rocket is at ground level
                bool alt_at_ground = (fabsf(cur_alt) <= LANDED_ALTITUDE_WINDOW_M) && 
                                     (fabsf(est_alt) <= LANDED_ALTITUDE_WINDOW_M);
                bool vel_at_rest   = (fabsf(est_vel) < LANDED_VELOCITY_THRESHOLD_MS);

                if (alt_at_ground && vel_at_rest) {
                    landed_samples_count++;
                    
                    #if ENABLE_USB_DEBUG
                    if (landed_samples_count % 100 == 0) {
                        printf("[FSM] Verifying landing... %d / %d samples at ground (Alt: %.2fm, Vel: %.2fm/s)\r\n", 
                               landed_samples_count, LANDED_CONSECUTIVE_SAMPLES, cur_alt, est_vel);
                    }
                    #endif

                    if (landed_samples_count >= LANDED_CONSECUTIVE_SAMPLES) {
                        printf("\r\n=======================================================\r\n");
                        printf("[FSM] DETECTED TOUCHDOWN / LANDING!\r\n");
                        printf("[FSM] Rocket at start baseline (Alt: %.2fm, Vel: %.2fm/s) sustained for %.1fs (%d samples)!\r\n", 
                               cur_alt, est_vel, (float)LANDED_CONSECUTIVE_SAMPLES / 100.0f, LANDED_CONSECUTIVE_SAMPLES);
                        printf("=======================================================\r\n\r\n");
                        transition_to(STATE_LANDED);
                    }
                } else {
                    landed_samples_count = 0;
                }
            }
            break;
            
        case STATE_LANDED:
            // Terminal recovery state:
            // Parachute stays deployed, recovery beacon LED stays on, and telemetry reports LANDED.
            // Stays in LANDED mode until physical retrieval (operator disarms with CMD_DISARM or 'X').
            break;
            
        case STATE_SAFE:
            // Mission accomplished. Standby.
            break;
    }
}