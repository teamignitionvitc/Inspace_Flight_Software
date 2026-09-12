#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "config/config.h"
#include "hal/hal_gpio.h"
#include "hal/hal_timer.h"
#include "middleware/scheduler.h"
#include "middleware/ipc.h"
#include "middleware/sensor_manager.h"
#include "estimation/kalman_filter.h"
#include "estimation/madgwick.h"
#include "flight/state_machine.h"
#include "flight/recovery.h"
#include "telemetry/telemetry.h"
#include "app/core_manager.h"
#include "hardware/watchdog.h"
#include <stdio.h>
#include <math.h>

#include "drivers/actuators/rgb_led.h"

// Shared sensor data structure
static sensor_data_t sensor_data;
static uint16_t packet_seq_num = 0;
static bool led_toggle = false;

// Task Declarations
static void task_flight_critical(void);
static void task_health_and_commands(void);
#define CORE1_HEALTH_TIMEOUT_MS 500

// Task lists
static task_t core0_tasks[] = {
    { task_flight_critical,    10, 0 }, // 100 Hz (every 10 ms)
    { task_health_and_commands, 1000, 0 }  // 1 Hz (every 1000 ms)
};

static void process_commands(void) {
    command_t cmd;
    while (ipc_receive_command(&cmd)) {
        switch (cmd.type) {
            case CMD_ARM_SYSTEM:
                state_machine_arm();
                telemetry_send_ascii_event(hal_timer_get_ms(), "SYSTEM ARMED");
                break;
                
            case CMD_DISARM_SYSTEM:
                state_machine_disarm();
                telemetry_send_ascii_event(hal_timer_get_ms(), "SYSTEM DISARMED");
                break;
                
            case CMD_SERVO_TEST:
                // Only allow servo testing before launch (on pad or boot)
                if (state_machine_get_state() == STATE_PAD_IDLE) {
                    telemetry_send_ascii_event(hal_timer_get_ms(), "SERVO TEST STARTED");
                    recovery_deploy_parachute();
                    hal_timer_delay_ms(1500);
                    recovery_disarm();
                    telemetry_send_ascii_event(hal_timer_get_ms(), "SERVO TEST COMPLETED");
                } else {
                    telemetry_send_ascii_event(hal_timer_get_ms(), "SERVO TEST BLOCKED (IN FLIGHT)");
                }
                break;
                
            case CMD_SET_ALTITUDE_REF:
                if (state_machine_get_state() == STATE_PAD_IDLE) {
                    sensor_manager_calibrate_altitude();
                    kalman_init(0.0f);
                    telemetry_send_ascii_event(hal_timer_get_ms(), "ALTITUDE CALIBRATED");
                }
                break;
                
            case CMD_STATUS:
                {
                    float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;
                    if (sensor_data.bno055_ok) {
                        roll = sensor_data.bno055.roll;
                        pitch = sensor_data.bno055.pitch;
                        yaw = sensor_data.bno055.yaw;
                    }
                    printf("\r\n=== SYSTEM STATUS REPORT ===\r\n");
                    printf("Flight State : %s\r\n", state_machine_get_state_name(state_machine_get_state()));
                    printf("Armed Status : %s\r\n", state_machine_is_armed() ? "ARMED" : "DISARMED");
                    printf("BMP390 Comm  : %s\r\n", sensor_data.bmp390_ok ? "OK" : "FAILED");
                    printf("BNO055 Comm  : %s\r\n", sensor_data.bno055_ok ? "OK" : "FAILED");
                    printf("Est Altitude : %.2f m\r\n", kalman_get_altitude());
                    printf("Est Velocity : %.2f m/s\r\n", kalman_get_velocity());
                    printf("Raw Baro Alt : %.2f m\r\n", sensor_data.bmp390_ok ? sensor_data.bmp390.altitude : 0.0f);
                    printf("Raw Pressure : %.1f Pa\r\n", sensor_data.bmp390_ok ? sensor_data.bmp390.pressure : 0.0f);
                    printf("Raw Temp     : %.2f C\r\n", sensor_data.bmp390_ok ? sensor_data.bmp390.temperature : 0.0f);
                    printf("BNO055 Orient: Roll: %.2f, Pitch: %.2f, Yaw: %.2f\r\n", roll, pitch, yaw);
                    printf("System Time  : %lu ms\r\n", (unsigned long)hal_timer_get_ms());
                    printf("============================\r\n");
                }
                break;
                
            case CMD_REBOOT_SYSTEM:
                telemetry_send_ascii_event(hal_timer_get_ms(), "REBOOTING SYSTEM");
                hal_timer_delay_ms(500);
                watchdog_reboot(0, 0, 0);
                break;
                
            case CMD_PING:
                telemetry_send_ascii_event(hal_timer_get_ms(), "PONG");
                break;
                
            default:
                break;
        }
    }
}

static void task_flight_critical(void) {
    // 1. Fetch updated data from sensor manager (BMP390, BNO055, MPU6050, DS3231, GPS)
    sensor_manager_update(&sensor_data);
    
    // 2. Perform Orientation Estimation
    float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;
    float vertical_accel_g = 0.0f;
    
    if (sensor_data.bno055_ok && 
        !isnan(sensor_data.bno055.roll) && !isinf(sensor_data.bno055.roll) &&
        !isnan(sensor_data.bno055.pitch) && !isinf(sensor_data.bno055.pitch) &&
        !isnan(sensor_data.bno055.yaw) && !isinf(sensor_data.bno055.yaw) &&
        !isnan(sensor_data.bno055.accel_z) && !isinf(sensor_data.bno055.accel_z)) {
        roll = sensor_data.bno055.roll;
        pitch = sensor_data.bno055.pitch;
        yaw = sensor_data.bno055.yaw;
        
        // Convert vertical linear acceleration to g
        vertical_accel_g = sensor_data.bno055.accel_z / 9.80665f;
    } 
    // Fallback: Fuse backup MPU6050 with Madgwick filter if BNO fails
    else if (sensor_data.mpu6050_ok) {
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
    
    // Set status flags
    packet.flags = 0;
    if (state_machine_is_armed())   packet.flags |= (1 << 0);
    if (packet.state > STATE_COAST) packet.flags |= (1 << 1); // deployed
    if (sensor_data.gps_ok)         packet.flags |= (1 << 2);
    if (sensor_data.bmp390_ok)      packet.flags |= (1 << 3);
    
    packet.seq = packet_seq_num++;
    packet.checksum = 0; // Calculated in telemetry.c
    
    // Send packet to Core 1 for logging and transmission at 10 Hz (every 10 loops of 100Hz task)
    static uint32_t telemetry_counter = 0;
    telemetry_counter++;
    if (telemetry_counter >= 10) {
        telemetry_counter = 0;
        ipc_send_telemetry(&packet);
    }
}

static void task_health_and_commands(void) {
    uint32_t now_ms = hal_timer_get_ms();
    if (!core_manager_is_healthy(now_ms, CORE1_HEALTH_TIMEOUT_MS)) {
        printf("[System] Core 1 stalled; rebooting for recovery\n");
        watchdog_reboot(0, 0, 0);
    }

    // 1. Update Onboard RGB LED based on Flight State & Sensor Health
    flight_state_t state = state_machine_get_state();
    led_toggle = !led_toggle;
    
    if (state == STATE_BOOT) {
        rgb_led_set_color(0, 0, 128); // Solid Blue (Booting)
    } 
    else if (state == STATE_PAD_IDLE) {
        bool sensor_error = (!sensor_data.bmp390_ok || !sensor_data.bno055_ok);
        bool armed = state_machine_is_armed();
        
        if (sensor_error) {
            // Flash Red (Critical Sensor Init Failure)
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
        rgb_led_set_color(128, 128, 128); // Solid White (Safe mode)
    }

    // Print heartbeat every 2 seconds to make sure user knows the board is running
    static uint32_t last_heartbeat = 0;
    if (hal_timer_get_ms() - last_heartbeat >= 2000) {
        last_heartbeat = hal_timer_get_ms();
        printf("[Heartbeat] State: %s | Armed: %s | BMP390: %s | BNO055: %s | Alt: %.2fm | Vel: %.2fm/s\r\n",
               state_machine_get_state_name(state),
               state_machine_is_armed() ? "YES" : "NO",
               sensor_data.bmp390_ok ? "OK" : "FAIL",
               sensor_data.bno055_ok ? "OK" : "FAIL",
               kalman_get_altitude(),
               kalman_get_velocity());
    }

    // 2. Read and process ground commands
    process_commands();
}

int main(void) {
    // 1. Initialize Pico SDK Standard Library
    stdio_init_all();
    
    // Allow USB serial time to stabilize
    sleep_ms(2000);
    printf("\n=========================================\n");
    printf("IGNITIA FLIGHT COMPUTER INITIALIZING...\n");
    printf("=========================================\n");
    
    // 2. Initialize Onboard RGB LED
    rgb_led_init();
    rgb_led_set_color(0, 0, 128); // Start in Boot state (Blue)
    
    // Set LoRa E220 M0 and M1 to LOW for transparent Normal Mode (0, 0)
    gpio_init(PIN_LORA_M0);
    gpio_set_dir(PIN_LORA_M0, GPIO_OUT);
    gpio_put(PIN_LORA_M0, 0);

    gpio_init(PIN_LORA_M1);
    gpio_set_dir(PIN_LORA_M1, GPIO_OUT);
    gpio_put(PIN_LORA_M1, 0);

    // LoRa AUX pin is an input (High = Idle/Ready, Low = Busy)
    gpio_init(PIN_LORA_AUX);
    gpio_set_dir(PIN_LORA_AUX, GPIO_IN);
    gpio_pull_up(PIN_LORA_AUX);

    // GNSS Reset pin - drive HIGH to release from reset
    gpio_init(PIN_GPS_RST);
    gpio_set_dir(PIN_GPS_RST, GPIO_OUT);
    gpio_put(PIN_GPS_RST, 1);
    
    // 3. Initialize cooperative inter-core channels
    ipc_init();
    
    // 4. Launch Core 1 (Telemetry, Logging, Command receiver)
    core_manager_init();
    
    // 5. Initialize Sensor Drivers and bus interfaces
    bool sensors_ok = sensor_manager_init();
    
    // Read initial sensor values to set starting altitude for Kalman
    float start_alt = 0.0f;
    if (sensors_ok) {
        sensor_data_t init_data;
        sensor_manager_update(&init_data);
        if (init_data.bmp390_ok) {
            start_alt = init_data.bmp390.altitude;
        }
    }
    
    // 6. Initialize Kalman and Madgwick filter parameters
    kalman_init(start_alt);
    madgwick_init(100.0f, 0.1f);
    
    // 7. Initialize State Machine
    state_machine_init();
    
    if (sensors_ok) {
        printf("[System] All sensors initialized successfully.\n");
    } else {
        printf("[System] WARNING: Some sensors failed initialization. Running in degraded mode.\n");
    }
    
    printf("[System] Core 0 task scheduler starting...\n");
    
    // 8. Execute cooperative scheduler loop
    scheduler_init();
    watchdog_enable(2000, true);
    
    while (true) {
        scheduler_run_tasks(core0_tasks, sizeof(core0_tasks) / sizeof(task_t));
        watchdog_update();
    }
    
    return 0;
}
