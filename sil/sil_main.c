#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <unistd.h>
#include <time.h>

#include "sil_physics.h"
#include "flight/state_machine.h"
#include "flight/apogee_detect.h"
#include "flight/recovery.h"
#include "estimation/kalman_filter.h"
#include "estimation/madgwick.h"
#include "config/mission_config.h"
#include "middleware/sensor_manager.h"
#include "middleware/ipc.h"

// ============================================================
// Mock Hardware Interfaces for SIL
// ============================================================
static uint32_t sil_system_time_ms = 0;
static int sil_servo_angle = SERVO_ARMED_ANGLE;
static bool sil_parachute_deployed = false;
static float sil_ground_alt_ref = 0.0f;

uint32_t hal_timer_get_ms(void) {
    return sil_system_time_ms;
}

void recovery_init(void) {
    sil_servo_angle = SERVO_ARMED_ANGLE;
    sil_parachute_deployed = false;
}

void recovery_deploy_parachute(void) {
    sil_servo_angle = SERVO_DEPLOYED_ANGLE;
    sil_parachute_deployed = true;
    fprintf(stderr, "\r\n[ACTUATOR EVENT] >>> PARACHUTE SERVO DEPLOYED: Angle=%d° <<<\r\n\n", SERVO_DEPLOYED_ANGLE);
}

void recovery_disarm(void) {
    sil_servo_angle = SERVO_ARMED_ANGLE;
    sil_parachute_deployed = false;
    fprintf(stderr, "\r\n[ACTUATOR EVENT] >>> PARACHUTE SERVO LOCKED: Angle=%d° <<<\r\n\n", SERVO_ARMED_ANGLE);
}

// Compute checksum matching flight firmware
static uint8_t compute_checksum(const telemetry_packet_t *pkt) {
    uint8_t c = 0;
    const uint8_t *p = (const uint8_t*)pkt;
    for (size_t i = 0; i < sizeof(telemetry_packet_t) - 1; i++) {
        c ^= p[i];
    }
    return c;
}

// ============================================================
// Main SIL Execution Engine
// ============================================================
int main(int argc, char **argv) {
    bool realtime_mode = false;
    bool csv_stream_mode = false;
    double max_sim_time_s = 60.0;
    double speed_multiplier = 1.0;

    // Parse command line arguments
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--realtime") == 0) {
            realtime_mode = true;
            speed_multiplier = 1.0;
        } else if (strcmp(argv[i], "--csv") == 0) {
            csv_stream_mode = true;
        } else if (strcmp(argv[i], "--speed") == 0 && i + 1 < argc) {
            speed_multiplier = atof(argv[++i]);
            if (speed_multiplier <= 0.0) speed_multiplier = 1.0;
            realtime_mode = true;
        } else if (strcmp(argv[i], "--duration") == 0 && i + 1 < argc) {
            max_sim_time_s = atof(argv[++i]);
        }
    }

    fprintf(stderr, "================================================================================\n");
    fprintf(stderr, "  INSPACE FLIGHT SOFTWARE - SOFTWARE-IN-THE-LOOP (SIL) SIMULATOR\n");
    fprintf(stderr, "  Mode: %s | Max Duration: %.1fs | Physics Step: 2ms (500Hz) | Loop: 10ms (100Hz)\n",
            realtime_mode ? "Wall-Clock Paced" : "Fast-Forward", max_sim_time_s);
    fprintf(stderr, "================================================================================\n\n");

    // Initialize Physics Engine
    sil_physics_init(0.0);

    // Initialize Flight Computer Subsystems
    kalman_init(0.0f);
    madgwick_init(100.0f, 0.1f);
    state_machine_init();
    recovery_init();

    // Standard CSV Header matching Ground Station
    if (csv_stream_mode) {
        printf("timestamp_ms,seq,state,armed,altitude_m,velocity_ms,accel_g,roll,pitch,yaw,bmp_press_pa,bmp_temp_c,bno_ax,bno_ay,bno_az,bno_gx,bno_gy,bno_gz,mpu_ax,mpu_ay,mpu_az,mpu_gx,mpu_gy,mpu_gz,gps_lat,gps_lon,gps_sats,flags\n");
    }

    sensor_data_t sensor_data;
    memset(&sensor_data, 0, sizeof(sensor_data));

    uint16_t packet_seq = 0;
    flight_state_t last_state = state_machine_get_state();
    uint32_t last_telemetry_out_ms = 0;

    // Simulated timeline events for nominal autonomous flight:
    // T = 0.5s: Ground station commands PAD MODE ('m')
    // T = 1.0s: Sensor manager calibrates ground altitude ('c')
    // T = 1.5s: Ground station arms rocket ('a')
    // T = 2.0s: Motor ignition (Launch!)
    bool pad_commanded = false;
    bool cal_commanded = false;
    bool arm_commanded = false;
    bool launch_commanded = false;

    struct timespec loop_start_time;
    clock_gettime(CLOCK_MONOTONIC, &loop_start_time);

    // Main 100 Hz Flight Control Loop (10ms per tick)
    while (sil_system_time_ms < (uint32_t)(max_sim_time_s * 1000.0)) {
        double current_sim_time_s = sil_system_time_ms / 1000.0;

        // 1. Mission timeline event dispatch
        if (!pad_commanded && current_sim_time_s >= 0.5) {
            pad_commanded = true;
            state_machine_set_pad_mode();
            fprintf(stderr, "[T=%5.2fs] Ground Command >> PAD MODE ('m') received. State -> PAD_IDLE\n", current_sim_time_s);
        }
        if (!cal_commanded && current_sim_time_s >= 1.0) {
            cal_commanded = true;
            // Calibrate ground altitude reference from BMP390 reading
            sil_sensors_update(sil_system_time_ms, &sensor_data);
            sil_ground_alt_ref = sensor_data.bmp390.altitude;
            kalman_init(0.0f);
            fprintf(stderr, "[T=%5.2fs] Ground Command >> CALIBRATE ALL ('c'). Pad Elevation Ref = %.2fm -> Rel Alt zeroed to 0.00m\n", 
                    current_sim_time_s, sil_ground_alt_ref);
        }
        if (!arm_commanded && current_sim_time_s >= 1.5) {
            arm_commanded = true;
            state_machine_arm();
            fprintf(stderr, "[T=%5.2fs] Ground Command >> ARM ('a') received. Rocket is ARMED for launch!\n", current_sim_time_s);
        }
        if (!launch_commanded && current_sim_time_s >= 2.0) {
            launch_commanded = true;
            sil_physics_ignite_motor();
            fprintf(stderr, "[T=%5.2fs] IGNITION! Solid rocket motor fired (Peak Thrust = 62N)!\n", current_sim_time_s);
        }

        // 2. High-Fidelity Physics Step (Sub-stepping 5 x 2ms = 10ms)
        for (int step = 0; step < 5; step++) {
            sil_physics_step(0.002, sil_parachute_deployed);
        }

        sil_system_time_ms += 10; // Advance flight computer clock by 10ms (100 Hz)

        // 3. Sensor Emulators at authentic hardware rates
        sil_sensors_update(sil_system_time_ms, &sensor_data);

        // Apply ground altitude zeroing
        if (cal_commanded) {
            sensor_data.bmp390.altitude -= sil_ground_alt_ref;
        }

        // 4. State Estimation & Attitude Filtering (100 Hz)
        float roll = sensor_data.bno055.roll;
        float pitch = sensor_data.bno055.pitch;
        float yaw = sensor_data.bno055.yaw;
        float vertical_accel_ms2 = sensor_data.bno055.accel_z;

        // Kalman Filter Predict & Update
        kalman_predict(vertical_accel_ms2, 0.01f);
        if (sensor_data.bmp390_ok) {
            kalman_update(sensor_data.bmp390.altitude);
        }

        // 5. Update Master Flight State Machine (100 Hz)
        state_machine_update(&sensor_data);
        flight_state_t cur_state = state_machine_get_state();

        // Detect State Changes
        if (cur_state != last_state) {
            const sil_true_state_t *truth = sil_physics_get_true_state();
            fprintf(stderr, "\r\n>>> [FSM STATE TRANSITION] %s -> %s at T=%.2fs (True Alt: %.1fm | Est Alt: %.1fm | Vel: %+.1fm/s | Accel: %+.1fg) <<<\r\n\n",
                    state_machine_get_state_name(last_state),
                    state_machine_get_state_name(cur_state),
                    truth->time_s,
                    truth->altitude_m,
                    kalman_get_altitude(),
                    kalman_get_velocity(),
                    truth->accel_g);
            last_state = cur_state;
        }

        // 6. Generate Telemetry Stream (at 10 Hz rate = every 100ms)
        if (sil_system_time_ms - last_telemetry_out_ms >= 100) {
            last_telemetry_out_ms = sil_system_time_ms;
            packet_seq++;

            telemetry_packet_t pkt;
            memset(&pkt, 0, sizeof(pkt));
            pkt.timestamp_ms = sil_system_time_ms;
            pkt.state = (uint8_t)cur_state;
            pkt.altitude = kalman_get_altitude();
            pkt.velocity = kalman_get_velocity();
            pkt.accel = vertical_accel_ms2 / SIL_GRAVITY;
            pkt.roll = roll;
            pkt.pitch = pitch;
            pkt.yaw = yaw;
            pkt.gps_lat = sensor_data.gps.latitude;
            pkt.gps_lon = sensor_data.gps.longitude;
            pkt.gps_sats = sensor_data.gps.sats_count;

            pkt.bno_accel_x = sensor_data.bno055.accel_x;
            pkt.bno_accel_y = sensor_data.bno055.accel_y;
            pkt.bno_accel_z = sensor_data.bno055.accel_z;
            pkt.bno_gyro_x  = sensor_data.bno055.gyro_x;
            pkt.bno_gyro_y  = sensor_data.bno055.gyro_y;
            pkt.bno_gyro_z  = sensor_data.bno055.gyro_z;

            pkt.mpu_accel_x = sensor_data.mpu6050.accel_x;
            pkt.mpu_accel_y = sensor_data.mpu6050.accel_y;
            pkt.mpu_accel_z = sensor_data.mpu6050.accel_z;
            pkt.mpu_gyro_x  = sensor_data.mpu6050.gyro_x;
            pkt.mpu_gyro_y  = sensor_data.mpu6050.gyro_y;
            pkt.mpu_gyro_z  = sensor_data.mpu6050.gyro_z;

            pkt.bmp_press = sensor_data.bmp390.pressure;
            pkt.bmp_temp  = sensor_data.bmp390.temperature;

            pkt.flags = 0;
            if (state_machine_is_armed()) pkt.flags |= (1 << 0);
            if (sil_parachute_deployed)   pkt.flags |= (1 << 1);

            pkt.seq = packet_seq;
            pkt.checksum = compute_checksum(&pkt);

            if (csv_stream_mode) {
                printf("%u,%u,%s,%u,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.6f,%.6f,%u,%u\n",
                       pkt.timestamp_ms, pkt.seq, state_machine_get_state_name(cur_state),
                       (pkt.flags & 1) ? 1 : 0,
                       pkt.altitude, pkt.velocity, pkt.accel,
                       pkt.roll, pkt.pitch, pkt.yaw,
                       pkt.bmp_press, pkt.bmp_temp,
                       pkt.bno_accel_x, pkt.bno_accel_y, pkt.bno_accel_z,
                       pkt.bno_gyro_x, pkt.bno_gyro_y, pkt.bno_gyro_z,
                       pkt.mpu_accel_x, pkt.mpu_accel_y, pkt.mpu_accel_z,
                       pkt.mpu_gyro_x, pkt.mpu_gyro_y, pkt.mpu_gyro_z,
                       pkt.gps_lat, pkt.gps_lon, pkt.gps_sats, pkt.flags);
                fflush(stdout);
            } else {
                const sil_true_state_t *truth = sil_physics_get_true_state();
                fprintf(stderr, "\r[T=%5.2fs] %-16s | Alt: %5.1fm (Est: %5.1fm) | Vel: %+5.1fm/s (Est: %+5.1fm/s) | Accel: %+4.1fg | Chute: %s",
                        truth->time_s,
                        state_machine_get_state_name(cur_state),
                        truth->altitude_m,
                        kalman_get_altitude(),
                        truth->velocity_ms,
                        kalman_get_velocity(),
                        truth->accel_g,
                        sil_parachute_deployed ? "DEPLOYED (90°)" : "ARMED (10°)");
                fflush(stderr);
            }
        }

        // 7. Wall-Clock Pacing for Real-Time Execution
        if (realtime_mode) {
            double target_elapsed_s = (sil_system_time_ms / 1000.0) / speed_multiplier;
            struct timespec now;
            clock_gettime(CLOCK_MONOTONIC, &now);
            double actual_elapsed_s = (now.tv_sec - loop_start_time.tv_sec) + 
                                     (now.tv_nsec - loop_start_time.tv_nsec) * 1e-9;
            if (target_elapsed_s > actual_elapsed_s) {
                usleep((useconds_t)((target_elapsed_s - actual_elapsed_s) * 1e6));
            }
        }

        // Stop simulation when mission finishes and landed
        if (cur_state == STATE_SAFE && launch_commanded && sil_system_time_ms > 25000) {
            fprintf(stderr, "\r\n\n[MISSION COMPLETE] Rocket has landed safely and returned to SAFE standby.\r\n");
            break;
        }
    }

    fprintf(stderr, "\n================================================================================\n");
    fprintf(stderr, "  SIL SIMULATION FINISHED\n");
    fprintf(stderr, "================================================================================\n");

    return 0;
}
