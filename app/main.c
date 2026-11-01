#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "config/config.h"
#include "hal/hal_gpio.h"
#include "hal/hal_timer.h"
#include "hal/hal_uart.h"
#include "middleware/scheduler.h"
#include "middleware/ipc.h"
#include "middleware/sensor_manager.h"
#include "estimation/kalman_filter.h"
#include "estimation/madgwick.h"
#include "flight/state_machine.h"
#include "flight/recovery.h"
#include "telemetry/telemetry.h"
#include "app/core_manager.h"
#include "core/state_recovery.h"
#include "hardware/watchdog.h"
#include <stdio.h>
#include <math.h>

#include "drivers/actuators/rgb_led.h"
#include "drivers/actuators/buzzer.h"

// Shared sensor data structure
static sensor_data_t sensor_data;
static uint16_t packet_seq_num = 0;
static bool led_toggle = false;

// Aerospace Fail-Safe: HardFault Recovery Handler
// Never hang the flight computer in an infinite loop during a mission!
// If an unexpected fault occurs, deploy parachute and reboot immediately so
// the state recovery engine restores active flight within 30ms!
void isr_hardfault(void) {
    recovery_deploy_parachute();
    #if ENABLE_BUZZER
    buzzer_off();
    #endif
    watchdog_reboot(0, 0, 0);
    while (1) {
        tight_loop_contents();
    }
}

// Task Declarations
static void task_flight_critical(void);
static void task_health_and_commands(void);
// Core 1 must update its heartbeat at least this often.
// 5000ms gives plenty of margin to prevent false watchdog reboots
#define CORE1_HEALTH_TIMEOUT_MS 5000

// Task lists
static task_t core0_tasks[] = {
    { task_flight_critical,    10, 0 }, // 100 Hz (every 10 ms)
    { task_health_and_commands, 1000, 0 }  // 1 Hz (every 1000 ms)
};

static void poll_usb_commands(void) {
    int ch = getchar_timeout_us(0);
    while (ch != PICO_ERROR_TIMEOUT && ch > 0) {
        char c = (char)ch;
        static char usb_cmd_buf[32];
        static size_t usb_cmd_len = 0;

        if (c == '\r' || c == '\n') {
            if (usb_cmd_len > 0) {
                usb_cmd_buf[usb_cmd_len] = '\0';
                command_t cmd = { CMD_NONE, 0 };
                if (parse_command_str(usb_cmd_buf, &cmd)) {
                    #if ENABLE_USB_DEBUG
                    printf("\r\n[USB CLI] Executing: '%s'\r\n", usb_cmd_buf);
                    #endif
                    ipc_send_command(&cmd);
                } else {
                    #if ENABLE_USB_DEBUG
                    printf("\r\n[USB CLI] Unknown command: '%s' (Valid: M=PAD, X=SAFE, A=ARM, D=DISARM, S=STATUS, P=PING, T=TEST, C=CAL_ALL, L=LORA_RESET, W=WIPE)\r\n", usb_cmd_buf);
                    #endif
                }
                usb_cmd_len = 0;

            }
        } else if (c >= 32 && c <= 126) {
            // Single character instant shortcut: 'a', 'd', 's', 'p', 't', 'c', 'w'
            char single_str[2] = { c, '\0' };
            command_t single_cmd = { CMD_NONE, 0 };
            if (usb_cmd_len == 0 && parse_command_str(single_str, &single_cmd)) {
                #if ENABLE_USB_DEBUG
                printf("\r\n[USB CLI] Shortcut Key: '%c'\r\n", c);
                #endif
                ipc_send_command(&single_cmd);
            } else if (usb_cmd_len < sizeof(usb_cmd_buf) - 1) {
                usb_cmd_buf[usb_cmd_len++] = c;
            } else {
                usb_cmd_len = 0;
            }
        }
        ch = getchar_timeout_us(0);
    }
}

static void process_commands(void) {
    // Check USB terminal input directly
    poll_usb_commands();

    command_t cmd;
    while (ipc_receive_command(&cmd)) {

        // Visual indicator: Orange LED indicates command popped and being executed by Core 0
        rgb_led_set_color(255, 128, 0);

        switch (cmd.type) {
            case CMD_ARM_SYSTEM:
                if (state_machine_is_in_flight()) {
                    telemetry_send_ascii_event(hal_timer_get_ms(), "ARM BLOCKED: IN FLIGHT");
                    #if ENABLE_USB_DEBUG
                    printf("\r\n>>> [CMD NACK] Cannot ARM while rocket is in flight! <<<\r\n");
                    #endif
                } else if (state_machine_get_state() == STATE_SAFE) {
                    telemetry_send_ascii_event(hal_timer_get_ms(), "BLOCKED: IN SAFE MODE");
                    #if ENABLE_USB_DEBUG
                    printf("\r\n>>> [CMD NACK] Cannot ARM in Safe Mode. Send 'm' or 'PAD' first. <<<\r\n");
                    #endif
                } else {
                    // Re-zero altitude at launch pad upon arming
                    sensor_manager_calibrate_altitude();
                    kalman_init(0.0f);
                    if (state_machine_arm()) {
                        telemetry_send_ascii_event(hal_timer_get_ms(), "SYSTEM ARMED (ALT ZEROED)");
                        #if ENABLE_USB_DEBUG
                        printf("\r\n>>> [CMD ACK] SYSTEM ARMED (Altitude zeroed to 0.00m, ready for launch) <<<\r\n");
                        #endif
                    }
                }
                break;
                
            case CMD_DISARM_SYSTEM:
                if (state_machine_is_in_flight()) {
                    telemetry_send_ascii_event(hal_timer_get_ms(), "DISARM BLOCKED: IN FLIGHT");
                    #if ENABLE_USB_DEBUG
                    printf("\r\n>>> [CMD NACK] DISARM BLOCKED: Rocket is in flight! <<<\r\n");
                    #endif
                } else {
                    if (state_machine_disarm()) {
                        telemetry_send_ascii_event(hal_timer_get_ms(), "SYSTEM DISARMED");
                        #if ENABLE_USB_DEBUG
                        printf("[CMD ACK] SYSTEM DISARMED\r\n");
                        #endif
                    }
                }
                break;
                
            case CMD_SERVO_TEST:
                // Only allow servo testing before launch (on pad or boot)
                if (state_machine_get_state() == STATE_PAD_IDLE && !state_machine_is_armed()) {
                    telemetry_send_ascii_event(hal_timer_get_ms(), "SERVO TEST STARTED");
                    recovery_deploy_parachute();
                    #if ENABLE_USB_DEBUG
                    printf("[CMD ACK] SERVO TEST STARTED (Parachute deployed)\r\n");
                    #endif
                } else {
                    telemetry_send_ascii_event(hal_timer_get_ms(), "SERVO TEST BLOCKED");
                    #if ENABLE_USB_DEBUG
                    printf("[CMD NACK] SERVO TEST BLOCKED (Rocket armed or in flight)\r\n");
                    #endif
                }
                break;
                
            case CMD_SWITCH_TO_PAD_MODE:
                if (state_machine_is_in_flight()) {
                    telemetry_send_ascii_event(hal_timer_get_ms(), "PAD BLOCKED: IN FLIGHT");
                    #if ENABLE_USB_DEBUG
                    printf("\r\n>>> [CMD NACK] SWITCH TO PAD MODE BLOCKED: Rocket is in flight! <<<\r\n");
                    #endif
                } else {
                    // Calibrate all sensors (Barometer, BNO055, MPU6050) and zero filters when entering pad mode
                    sensor_manager_calibrate_all();
                    state_machine_set_pad_mode();
                    telemetry_send_ascii_event(hal_timer_get_ms(), "PAD MODE (SENSORS ZEROED)");
                    #if ENABLE_USB_DEBUG
                    printf("\r\n>>> [CMD ACK] SWITCHED TO PAD MODE (All sensors calibrated, flight loop active) <<<\r\n");
                    #endif
                }
                break;

            case CMD_SWITCH_TO_SAFE_MODE:
                if (state_machine_is_in_flight()) {
                    telemetry_send_ascii_event(hal_timer_get_ms(), "SAFE BLOCKED: IN FLIGHT");
                    #if ENABLE_USB_DEBUG
                    printf("\r\n>>> [CMD NACK] SWITCH TO SAFE MODE BLOCKED: Rocket is in flight! <<<\r\n");
                    #endif
                } else if (state_machine_is_armed()) {
                    telemetry_send_ascii_event(hal_timer_get_ms(), "SAFE BLOCKED: ARMED");
                    #if ENABLE_USB_DEBUG
                    printf("\r\n>>> [CMD NACK] SWITCH TO SAFE MODE BLOCKED: Rocket is ARMED. Send 'D' or 'DISARM' first! <<<\r\n");
                    #endif
                } else {
                    if (state_machine_set_safe_mode()) {
                        telemetry_send_ascii_event(hal_timer_get_ms(), "In safe Mode");
                        #if ENABLE_USB_DEBUG
                        printf("\r\n>>> [CMD ACK] SWITCHED TO SAFE MODE <<<\r\n");
                        #endif
                    }
                }
                break;

            case CMD_SET_ALTITUDE_REF:
                // Calibrate all sensors directly (Barometer, BNO055, MPU6050) & reset estimators
                sensor_manager_calibrate_all();
                telemetry_send_ascii_event(hal_timer_get_ms(), "ALL SENSORS CALIBRATED");
                #if ENABLE_USB_DEBUG
                printf("\r\n>>> [CMD ACK] ALL SENSORS CALIBRATED (Alt, BNO055, MPU6050 zeroed) <<<\r\n");
                #endif
                break;

            case CMD_RADIO_RESET:
                // Perform complete hardware reset of LoRa module via M0/M1 and sleep reset command
                telemetry_reset_lora();
                telemetry_send_ascii_event(hal_timer_get_ms(), "LORA RESET OK");
                #if ENABLE_USB_DEBUG
                printf("\r\n>>> [CMD ACK] LORA MODULE RESET (Hardware reset pulsed, buffers flushed) <<<\r\n");
                #endif
                break;

            case CMD_WIPE_CACHE:
                #if ENABLE_STATE_RECOVERY
                state_recovery_wipe();
                #endif
                state_machine_set_safe_mode();
                // Visual confirmation: All 3 LEDs flash 3 times
                for (int k = 0; k < 3; k++) {
                    debug_led_set(true, true, true);
                    hal_timer_delay_ms(150);
                    debug_led_set(false, false, false);
                    hal_timer_delay_ms(150);
                }
                rgb_led_set_color(0, 255, 255); // Return to Safe Mode (Cyan)
                telemetry_send_ascii_event(hal_timer_get_ms(), "CACHE WIPED: CLEAN START");
                #if ENABLE_USB_DEBUG
                printf("\r\n>>> [CMD ACK] FLIGHT CACHE WIPED. SYSTEM RESTARTED FROM BEGINNING (SAFE MODE). <<<\r\n");
                #endif
                break;


                
            case CMD_STATUS:
                {
                    char status_buf[48];
                    snprintf(status_buf, sizeof(status_buf), "STATE:%s ARM:%s BMP:%s BNO:%s",
                             state_machine_get_state_name(state_machine_get_state()),
                             state_machine_is_armed() ? "YES" : "NO",
                             sensor_data.bmp390_ok ? "OK" : "FAIL",
                             sensor_data.bno055_ok ? "OK" : "FAIL");
                    telemetry_send_ascii_event(hal_timer_get_ms(), status_buf);
                }
                #if ENABLE_USB_DEBUG
                printf("\r\n=== SYSTEM STATUS REPORT ===\r\n");
                printf("Flight State : %s\r\n", state_machine_get_state_name(state_machine_get_state()));
                printf("Armed Status : %s\r\n", state_machine_is_armed() ? "ARMED" : "DISARMED");
                printf("Comm Status  : BMP390=%s | BNO055=%s | MPU6050=%s | GPS=%s | RTC=%s\r\n", 
                    sensor_data.bmp390_ok ? "OK" : "FAIL",
                    sensor_data.bno055_ok ? "OK" : "FAIL",
                    sensor_data.mpu6050_ok ? "OK" : "FAIL",
                    sensor_data.gps_ok ? "OK" : "FAIL",
                    sensor_data.ds3231_ok ? "OK" : "FAIL");

                printf("Est Altitude : %.2f m\r\n", kalman_get_altitude());
                printf("Est Velocity : %.2f m/s\r\n", kalman_get_velocity());

                // BMP390
                printf("BMP390       : Alt: %.2f m | Press: %.1f Pa | Temp: %.2f C\r\n", 
                    sensor_data.bmp390_ok ? sensor_data.bmp390.altitude : 0.0f,
                    sensor_data.bmp390_ok ? sensor_data.bmp390.pressure : 0.0f,
                    sensor_data.bmp390_ok ? sensor_data.bmp390.temperature : 0.0f);

                // BNO055
                printf("BNO055 Orient: Roll: %.2f | Pitch: %.2f | Yaw: %.2f\r\n", 
                    sensor_data.bno055_ok ? sensor_data.bno055.roll : 0.0f,
                    sensor_data.bno055_ok ? sensor_data.bno055.pitch : 0.0f,
                    sensor_data.bno055_ok ? sensor_data.bno055.yaw : 0.0f);
                printf("BNO055 Accel : X: %.2f | Y: %.2f | Z: %.2f (m/s^2)\r\n", 
                    sensor_data.bno055_ok ? sensor_data.bno055.accel_x : 0.0f,
                    sensor_data.bno055_ok ? sensor_data.bno055.accel_y : 0.0f,
                    sensor_data.bno055_ok ? sensor_data.bno055.accel_z : 0.0f);
                printf("BNO055 Gyro  : X: %.2f | Y: %.2f | Z: %.2f (deg/s)\r\n", 
                    sensor_data.bno055_ok ? sensor_data.bno055.gyro_x : 0.0f,
                    sensor_data.bno055_ok ? sensor_data.bno055.gyro_y : 0.0f,
                    sensor_data.bno055_ok ? sensor_data.bno055.gyro_z : 0.0f);

                // MPU6050
                printf("MPU6050 Accel: X: %.2f | Y: %.2f | Z: %.2f (g)\r\n", 
                    sensor_data.mpu6050_ok ? sensor_data.mpu6050.accel_x : 0.0f,
                    sensor_data.mpu6050_ok ? sensor_data.mpu6050.accel_y : 0.0f,
                    sensor_data.mpu6050_ok ? sensor_data.mpu6050.accel_z : 0.0f);
                printf("MPU6050 Gyro : X: %.2f | Y: %.2f | Z: %.2f (deg/s)\r\n", 
                    sensor_data.mpu6050_ok ? sensor_data.mpu6050.gyro_x : 0.0f,
                    sensor_data.mpu6050_ok ? sensor_data.mpu6050.gyro_y : 0.0f,
                    sensor_data.mpu6050_ok ? sensor_data.mpu6050.gyro_z : 0.0f);
                printf("MPU6050 Temp : %.2f C\r\n",
                    sensor_data.mpu6050_ok ? sensor_data.mpu6050.temp : 0.0f);

                // GPS
                printf("GPS          : Lat: %.6f | Lon: %.6f | Sats: %d\r\n",
                    sensor_data.gps_ok ? sensor_data.gps.latitude : 0.0f,
                    sensor_data.gps_ok ? sensor_data.gps.longitude : 0.0f,
                    sensor_data.gps_ok ? sensor_data.gps.sats_count : 0);

                // RTC
                if (sensor_data.ds3231_ok) {
                    printf("RTC Time     : 20%02d-%02d-%02d %02d:%02d:%02d\r\n",
                        sensor_data.rtc_time.year, sensor_data.rtc_time.month, sensor_data.rtc_time.date,
                        sensor_data.rtc_time.hour, sensor_data.rtc_time.minute, sensor_data.rtc_time.second);
                } else {
                    printf("RTC Time     : N/A\r\n");
                }

                printf("System Time  : %lu ms\r\n", (unsigned long)hal_timer_get_ms());
                printf("============================\r\n");
                #endif
                break;
                
            case CMD_REBOOT_SYSTEM:
                #if ENABLE_USB_DEBUG
                printf("[CMD ACK] REBOOTING SYSTEM requested (Watchdog reboot bypassed during test).\r\n");
                #endif
                telemetry_send_ascii_event(hal_timer_get_ms(), "REBOOTING SYSTEM");
                // hal_timer_delay_ms(500);
                // watchdog_reboot(0, 0, 0);
                break;

            case CMD_PING:
                telemetry_send_ascii_event(hal_timer_get_ms(), "PONG (ACK)");
                #if ENABLE_USB_DEBUG
                printf("[CMD ACK] PONG (ACK)\r\n");
                #endif
                break;
                
            default:
                break;
        }
    }
}

static void task_flight_critical(void) {
    flight_state_t cur_state = state_machine_get_state();
    uint32_t now = hal_timer_get_ms();

    #if ENABLE_BUZZER
    buzzer_update(cur_state, state_machine_is_armed(), now);
    #endif

    // Update recovery actuators and enforce MOSFET safety cutoff
    recovery_update(now);

    // SAFE MODE: No flight logic, orientation estimation, or Kalman filter is running.
    // Transmit periodic "In safe Mode" telemetry event every 1 second over LoRa
    if (cur_state == STATE_SAFE) {
        static uint32_t last_safe_msg = 0;
        if (now - last_safe_msg >= 1000) {
            last_safe_msg = now;
            telemetry_send_ascii_event(now, "In safe Mode");
        }

        // Keep command receiver active at 100Hz
        process_commands();
        return;
    }

    // 1. Fetch updated data from sensor manager (BMP390, BNO055, MPU6050, DS3231, GPS)
    sensor_manager_update(&sensor_data);

    
    // 2. Perform Orientation Estimation
    float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;
    float vertical_accel_g = 0.0f;
    
    if (sensor_data.bno055_ok && 
        !isnan(sensor_data.bno055.roll) && !isinf(sensor_data.bno055.roll) &&
        !isnan(sensor_data.bno055.pitch) && !isinf(sensor_data.bno055.pitch) &&
        !isnan(sensor_data.bno055.yaw) && !isinf(sensor_data.bno055.yaw) &&
        !isnan(sensor_data.bno055.accel_z) && !isinf(sensor_data.bno055.accel_z) &&
        fabsf(sensor_data.bno055.accel_z) < 250.0f) { // Validate realistic physical acceleration (< 25g)
        roll = sensor_data.bno055.roll;
        pitch = sensor_data.bno055.pitch;
        yaw = sensor_data.bno055.yaw;
        
        // Convert vertical linear acceleration to g
        vertical_accel_g = sensor_data.bno055.accel_z / 9.80665f;
    } 
    // Fallback: Fuse backup MPU6050 with Madgwick filter if BNO fails
    else if (sensor_data.mpu6050_ok &&
             !isnan(sensor_data.mpu6050.accel_z) && !isinf(sensor_data.mpu6050.accel_z) &&
             fabsf(sensor_data.mpu6050.accel_z) < 25.0f) {
        // Convert gyro back to rad/s
        float gx_rad = sensor_data.mpu6050.gyro_x * 0.01745329f;
        float gy_rad = sensor_data.mpu6050.gyro_y * 0.01745329f;
        float gz_rad = sensor_data.mpu6050.gyro_z * 0.01745329f;
        
        madgwick_update_6dof(sensor_data.mpu6050.accel_x, 
                             sensor_data.mpu6050.accel_y, 
                             sensor_data.mpu6050.accel_z, 
                             gx_rad, gy_rad, gz_rad);
                             
        madgwick_get_euler(&roll, &pitch, &yaw);
        
        // Z-acceleration in body frame (excluding gravity offset)
        vertical_accel_g = sensor_data.mpu6050.accel_z - 1.0f;
    }

    // Safety Clamp: Rocket vertical acceleration cannot physically exceed [-10g, +25g]
    // Prevents corrupted sensor frames or register saturation from blowing up state estimation
    if (vertical_accel_g > 25.0f) vertical_accel_g = 25.0f;
    if (vertical_accel_g < -10.0f) vertical_accel_g = -10.0f;
    
    // 3. Perform Kalman State Estimation (Altitude & Velocity)
    #if ENABLE_KALMAN
    // Predict step (fuses accelerometer input, sample rate dt = 0.01s)
    // Convert g back to m/s^2 for physical prediction
    float accel_ms2 = vertical_accel_g * 9.80665f;
    kalman_predict(accel_ms2, 0.01f);
    
    // Update step (fuses barometric altitude)
    if (sensor_data.bmp390_ok && !isnan(sensor_data.bmp390.altitude) && !isinf(sensor_data.bmp390.altitude)) {
        kalman_update(sensor_data.bmp390.altitude);
    }
    #endif
    
    // 4. Update master Flight State Machine
    state_machine_update(&sensor_data);
    
    // 5. Package and push Telemetry Packet to Core 1 via IPC
    telemetry_packet_t packet;
    packet.timestamp_ms = sensor_data.timestamp_ms;
    packet.state = (uint8_t)state_machine_get_state();
    
    #if ENABLE_KALMAN
    packet.altitude = kalman_get_altitude();
    packet.velocity = kalman_get_velocity();
    #else
    packet.altitude = sensor_data.bmp390_ok ? sensor_data.bmp390.altitude : 0.0f;
    packet.velocity = 0.0f;
    #endif
    
    packet.accel = vertical_accel_g;
    packet.roll = roll;
    packet.pitch = pitch;
    packet.yaw = yaw;
    packet.gps_lat = sensor_data.gps.latitude;
    packet.gps_lon = sensor_data.gps.longitude;
    packet.gps_sats = sensor_data.gps.sats_count;
    
    // BNO055 Raw Data
    if (sensor_data.bno055_ok) {
        packet.bno_accel_x = sensor_data.bno055.accel_x;
        packet.bno_accel_y = sensor_data.bno055.accel_y;
        packet.bno_accel_z = sensor_data.bno055.accel_z;
        packet.bno_gyro_x  = sensor_data.bno055.gyro_x;
        packet.bno_gyro_y  = sensor_data.bno055.gyro_y;
        packet.bno_gyro_z  = sensor_data.bno055.gyro_z;
    } else {
        packet.bno_accel_x = packet.bno_accel_y = packet.bno_accel_z = 0.0f;
        packet.bno_gyro_x  = packet.bno_gyro_y  = packet.bno_gyro_z  = 0.0f;
    }
    
    // MPU6050 Raw Data
    if (sensor_data.mpu6050_ok) {
        packet.mpu_accel_x = sensor_data.mpu6050.accel_x;
        packet.mpu_accel_y = sensor_data.mpu6050.accel_y;
        packet.mpu_accel_z = sensor_data.mpu6050.accel_z;
        packet.mpu_gyro_x  = sensor_data.mpu6050.gyro_x;
        packet.mpu_gyro_y  = sensor_data.mpu6050.gyro_y;
        packet.mpu_gyro_z  = sensor_data.mpu6050.gyro_z;
    } else {
        packet.mpu_accel_x = packet.mpu_accel_y = packet.mpu_accel_z = 0.0f;
        packet.mpu_gyro_x  = packet.mpu_gyro_y  = packet.mpu_gyro_z  = 0.0f;
    }
    
    // BMP390 Raw Data
    if (sensor_data.bmp390_ok) {
        packet.bmp_press = sensor_data.bmp390.pressure;
        packet.bmp_temp  = sensor_data.bmp390.temperature;
    } else {
        packet.bmp_press = 0.0f;
        packet.bmp_temp  = 0.0f;
    }
    
    // Set status flags
    packet.flags = 0;
    if (state_machine_is_armed())   packet.flags |= (1 << 0);
    if (packet.state > STATE_COAST) packet.flags |= (1 << 1); // deployed
    if (sensor_data.gps_ok)         packet.flags |= (1 << 2);
    if (sensor_data.bmp390_ok)      packet.flags |= (1 << 3);
    
    packet.seq = packet_seq_num++;
    packet.checksum = 0; // Calculated in telemetry.c
    
    // Telemetry rate: 1 Hz (every 100 loops of 10ms) on pad/idle to keep RF airtime >70% clear for uplink commands;
    // 4 Hz (every 25 loops) during active flight phases.
    flight_state_t cur_fsm_state = state_machine_get_state();
    uint32_t lora_tx_interval = (cur_fsm_state == STATE_BOOT || cur_fsm_state == STATE_PAD_IDLE) ? 100 : 25;

    static uint32_t telemetry_counter = 0;
    telemetry_counter++;
    if (telemetry_counter >= lora_tx_interval) {
        telemetry_counter = 0;
        ipc_send_telemetry(&packet);
    }

    #if ENABLE_USB_DEBUG
    static uint32_t usb_ascii_counter = 0;
    usb_ascii_counter++;
    if (usb_ascii_counter >= 50) { // 2 Hz live ASCII stream over USB serial
        usb_ascii_counter = 0;
        gps_data_t gps_copy;
        gps_copy.latitude   = packet.gps_lat;
        gps_copy.longitude  = packet.gps_lon;
        gps_copy.altitude   = 0.0f;
        gps_copy.sats_count = packet.gps_sats;
        gps_copy.fix        = (packet.gps_sats > 0);
        telemetry_send_ascii_debug(&packet, &gps_copy);
    }
    #endif


    #if ENABLE_STATE_RECOVERY
    static flight_state_t prev_saved_state = STATE_SAFE;
    static uint32_t last_recovery_save_ms = 0;
    static float max_observed_alt = 0.0f;

    float cur_alt = packet.altitude;
    if (cur_alt > max_observed_alt) {
        max_observed_alt = cur_alt;
    }

    flight_state_t active_state = state_machine_get_state();
    bool state_changed = (active_state != prev_saved_state);
    bool periodic_save = (sensor_data.timestamp_ms - last_recovery_save_ms >= 500); // 2Hz save during active flight

    // Save if in active flight and either state changed or 500ms elapsed
    if (state_machine_is_armed() || active_state >= STATE_POWERED_ASCENT) {
        if (state_changed || (periodic_save && active_state >= STATE_POWERED_ASCENT && active_state < STATE_LANDED)) {
            last_recovery_save_ms = sensor_data.timestamp_ms;
            prev_saved_state = active_state;

            flight_recovery_record_t rec;
            rec.state = (uint8_t)active_state;
            rec.armed = state_machine_is_armed();
            rec.apogee_detected = (active_state >= STATE_APOGEE_DETECTED);
            rec.parachute_deployed = state_machine_is_parachute_deployed();
            rec.ground_alt_ref = sensor_manager_get_ground_ref();
            rec.last_altitude = cur_alt;
            rec.max_altitude = max_observed_alt;
            rec.last_velocity = packet.velocity;
            rec.flight_time_ms = sensor_data.timestamp_ms;
            rec.timestamp_ms = sensor_data.timestamp_ms;

            state_recovery_save(&rec);
        }
    }
    #endif

    // 6. Process ground commands immediately at 100Hz (within 10ms)
    process_commands();
}

static void task_health_and_commands(void) {
    uint32_t now_ms = hal_timer_get_ms();
    if (!core_manager_is_healthy(now_ms, CORE1_HEALTH_TIMEOUT_MS)) {
        #if ENABLE_USB_DEBUG
        static uint32_t last_stall_warn = 0;
        if (now_ms - last_stall_warn >= 3000) {
            last_stall_warn = now_ms;
            printf("[Warning] Core 1 heartbeat delayed. Relaunching Core 1...\n");
        }
        #endif
        multicore_reset_core1();
        core_manager_init();
    }

    // 1. Update Onboard RGB LED based on Flight State & Sensor Health
    flight_state_t state = state_machine_get_state();
    led_toggle = !led_toggle;
    
    if (state == STATE_BOOT) {
        rgb_led_set_color(0, 0, 128); // Solid Blue (Booting)
    } 
    else if (state == STATE_PAD_IDLE) {
        static int consecutive_sensor_errors = 0;
        bool sensor_error = (!sensor_data.bmp390_ok || !sensor_data.bno055_ok);
        if (sensor_error) {
            consecutive_sensor_errors++;
        } else {
            consecutive_sensor_errors = 0;
        }
        bool armed = state_machine_is_armed();
        
        if (consecutive_sensor_errors >= 2) {
            // Flash Red (Critical Sensor Init Failure sustained for >= 2 seconds)
            if (led_toggle) rgb_led_set_color(128, 0, 0);
            else rgb_led_set_color(0, 0, 0);
        } else if (armed) {
            // Flash Green (Armed & Ready)
            if (led_toggle) rgb_led_set_color(0, 128, 0);
            else rgb_led_set_color(0, 0, 0);
        } else if (!sensor_data.gps_ok) {
            // Solid Yellow (Pad Idle - No GPS fix, degraded mode warning)
            rgb_led_set_color(128, 64, 0);
        } else {
            // Solid Green (Pad Idle - All OK & GPS Fixed)
            rgb_led_set_color(0, 128, 0);
        }
    } 
    else if (state == STATE_POWERED_ASCENT || state == STATE_COAST) {
        // Flash Purple fast (Flight mode)
        if (led_toggle) rgb_led_set_color(128, 0, 128);
        else rgb_led_set_color(0, 0, 0);
    } 
    else if (state == STATE_APOGEE_DETECTED || state == STATE_PAYLOAD_SEPARATION || state == STATE_DESCENT) {
        // Flash Cyan (Descent / Recovery active)
        if (led_toggle) rgb_led_set_color(0, 128, 128);
        else rgb_led_set_color(0, 0, 0);
    } 
    else if (state == STATE_LANDED) {
        rgb_led_set_color(128, 32, 0); // Solid Orange (Landed)
    }
    else if (state == STATE_SAFE) {
        rgb_led_set_color(0, 255, 255); // Solid Cyan light glowing on LED when in Safe Mode
    }


    // Print heartbeat every 2 seconds to make sure user knows the board is running
    static uint32_t last_heartbeat = 0;
    if (hal_timer_get_ms() - last_heartbeat >= 2000) {
        last_heartbeat = hal_timer_get_ms();
        #if ENABLE_USB_DEBUG
        char last_c = core_manager_get_last_rx_char();
        printf("[Heartbeat] State: %s | Armed: %s | LoRa RX: %lu B (Last: 0x%02X '%c') | Cmds: %lu | Alt: %.2fm\r\n",
               state_machine_get_state_name(state),
               state_machine_is_armed() ? "YES" : "NO",
               (unsigned long)core_manager_get_lora_rx_bytes(),
               (unsigned char)last_c,
               (last_c >= 32 && last_c <= 126) ? last_c : ' ',
               (unsigned long)core_manager_get_lora_cmd_count(),
               sensor_data.bmp390_ok ? sensor_data.bmp390.altitude : 0.0f);
        #endif

    }

    // 2. Run deferred sensor recovery (safe here — this task runs at 1Hz and can block briefly)
    sensor_manager_run_deferred_recovery();
}

int main(void) {
    // 1. Initialize Pico SDK Standard Library
    stdio_init_all();
    
    // Allow USB serial time to stabilize
    sleep_ms(2000);
    printf("\n=========================================\n");
    printf("IGNITIA FLIGHT COMPUTER INITIALIZING...\n");
    printf("=========================================\n");
    
    if (watchdog_caused_reboot()) {
        printf("[CRITICAL DIAGNOSTIC] PREVIOUS REBOOT WAS CAUSED BY WATCHDOG RESET!\r\n");
    } else {
        printf("[System] Normal Power-On / Clean Hardware Reset.\r\n");
    }
    
    // 2. Initialize Onboard RGB LED & Buzzer
    rgb_led_init();
    rgb_led_set_color(0, 0, 128); // Start in Boot state (Blue)
    #if ENABLE_BUZZER
    buzzer_init();
    #endif
    
    // GNSS Reset pin - drive HIGH to release from reset
    gpio_init(PIN_GPS_RST);
    gpio_set_dir(PIN_GPS_RST, GPIO_OUT);
    gpio_put(PIN_GPS_RST, 1);
    
    // 2b. Initialize hardware UART interfaces before launching Core 1
    hal_uart_init();

    // 2c. Initialize and perform hardware reset on LoRa telemetry module
    #if ENABLE_LORA
    telemetry_init();
    #endif
    
    // 3. Initialize cooperative inter-core channels
    ipc_init();
    
    // 4. Launch Core 1 (Telemetry, Logging, Command receiver)
    core_manager_init();
    
    // 5. Initialize Sensor Drivers and check Non-Volatile Flight State Recovery
    flight_recovery_record_t recovery_rec;
    bool has_recovery = false;
    #if ENABLE_STATE_RECOVERY
    has_recovery = state_recovery_init(&recovery_rec);
    #endif

    bool in_flight_recovered = (has_recovery && state_recovery_is_in_flight(&recovery_rec));
    bool sensors_ok = false;
    float start_alt = 0.0f;

    if (in_flight_recovered) {
        printf("\r\n*****************************************************************\r\n");
        printf("[State Recovery] !!! IN-FLIGHT POWER RESET RECOVERY DETECTED !!!\r\n");
        printf("[State Recovery] Resuming flight in state: %s | Armed: %s\r\n",
               state_machine_get_state_name((flight_state_t)recovery_rec.state),
               recovery_rec.armed ? "YES" : "NO");
        printf("[State Recovery] Restoring Ground Baseline: %.2fm | Last Alt: %.2fm | Max Alt: %.2fm\r\n",
               recovery_rec.ground_alt_ref, recovery_rec.last_altitude, recovery_rec.max_altitude);
        printf("*****************************************************************\r\n\r\n");

        // Flash visual alert: Purple fast blink (3 times)
        for (int k = 0; k < 3; k++) {
            debug_led_set(true, false, true); // Purple
            sleep_ms(100);
            debug_led_set(false, false, false);
            sleep_ms(100);
        }

        // Initialize sensors using restored ground baseline without running pad zeroing
        sensors_ok = sensor_manager_init_recovered(recovery_rec.ground_alt_ref);
        start_alt = recovery_rec.last_altitude;

        // Initialize State Machine directly into recovered in-flight state
        state_machine_restore((flight_state_t)recovery_rec.state,
                              recovery_rec.armed,
                              recovery_rec.apogee_detected,
                              recovery_rec.parachute_deployed);

        telemetry_send_ascii_event(hal_timer_get_ms(), "POWER RESET: FLIGHT RESUMED");
    } else {
        // Standard pre-flight boot sequence
        sensors_ok = sensor_manager_init();
        if (sensors_ok) {
            sensor_data_t init_data;
            sensor_manager_update(&init_data);
            if (init_data.bmp390_ok) {
                start_alt = init_data.bmp390.altitude;
            }
        }
        state_machine_init();
        rgb_led_set_color(0, 255, 255); // Solid Cyan light glowing in Safe Mode
    }

    // 6. Initialize Kalman and Madgwick filter parameters
    kalman_init(start_alt);
    madgwick_init(100.0f, 0.1f);
    
    if (sensors_ok) {
        printf("[System] All sensors initialized successfully.\n");
    } else {
        printf("[System] WARNING: Some sensors failed initialization. Running in degraded mode.\n");
    }
    printf("[System] System is in SAFE MODE. Telecommands active. Send 'm' or 'PAD' to switch to Pad Mode.\r\n");
    printf("[System] Core 0 task scheduler starting...\n");

    
    // 8. Execute cooperative scheduler loop
    scheduler_init();
    watchdog_enable(3500, 1); // 3.5 second hardware watchdog timeout
    
    while (true) {
        scheduler_run_tasks(core0_tasks, sizeof(core0_tasks) / sizeof(task_t));
        watchdog_update();
    }
    
    return 0;
}
