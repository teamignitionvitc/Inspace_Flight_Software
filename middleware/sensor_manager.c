#include "sensor_manager.h"
#include "hal/hal_i2c.h"
#include "hal/hal_uart.h"
#include "hal/hal_timer.h"
#include "config/board_config.h"
#include "config/feature_config.h"
#include "estimation/kalman_filter.h"
#include "estimation/madgwick.h"
#include "drivers/actuators/rgb_led.h"
#include "flight/state_machine.h"
#include "hardware/watchdog.h"
#include <stdio.h>
#include <string.h>

static float initial_alt_sum = 0.0f;
static int initial_alt_samples = 0;
static float ground_alt_ref = 0.0f;
static gps_data_t gps_state;

// BNO055 calibration offsets / tares
static float bno_roll_tare = 0.0f;
static float bno_pitch_tare = 0.0f;
static float bno_yaw_tare = 0.0f;
static float bno_ax_offset = 0.0f;
static float bno_ay_offset = 0.0f;
static float bno_az_offset = 0.0f;
static float bno_gx_offset = 0.0f;
static float bno_gy_offset = 0.0f;
static float bno_gz_offset = 0.0f;

// MPU6050 calibration offsets
static float mpu_ax_offset = 0.0f;
static float mpu_ay_offset = 0.0f;
static float mpu_az_offset = 0.0f;
static float mpu_gx_offset = 0.0f;
static float mpu_gy_offset = 0.0f;
static float mpu_gz_offset = 0.0f;

// Power Stack backup telemetry & failover state
static power_stack_data_t power_stack_data = { 0 };
static bool bmp_failover_active = false;
static bool bno_failover_active = false;

// Maximum GPS UART bytes to process per 100Hz tick
// Prevents unbounded while-loop from stalling the flight task
#define GPS_MAX_BYTES_PER_TICK 64


bool sensor_manager_init(void) {
    // 1. Initialize I2C HAL
    hal_i2c_init();
    
    // 2. Initialize UART HAL (LoRa + GPS)
    hal_uart_init();
    
    // Initialize GPS parser state
    gps_nmea_init();
    memset(&gps_state, 0, sizeof(gps_data_t));
    
    // Sensor Power-On & Bus Settling Window: 1.0 second with pulsing Blue LED
    #if ENABLE_USB_DEBUG
    printf("[Sensor Manager] Allowing sensors 1.0s power-on settling time...\n");
    #endif
    for (int i = 0; i < 5; i++) {
        debug_led_blue(true);
        hal_timer_delay_ms(100);
        debug_led_blue(false);
        hal_timer_delay_ms(100);
    }
    
    bool all_ok = true;
    
    // 3. Initialize Sensors with settling retries
    #if ENABLE_BACKUP_IMU
    if (!mpu6050_init()) {
        hal_timer_delay_ms(150);
        if (!mpu6050_init()) {
            printf("[Sensor Manager] MPU6050 init FAILED\n");
            all_ok = false;
        } else {
            printf("[Sensor Manager] MPU6050 init OK (retry)\n");
        }
    } else {
        printf("[Sensor Manager] MPU6050 init OK\n");
    }
    #endif
    
    if (!bno055_init()) {
        hal_timer_delay_ms(250);
        if (!bno055_init()) {
            printf("[Sensor Manager] BNO055 init FAILED\n");
            all_ok = false;
        } else {
            printf("[Sensor Manager] BNO055 init OK (retry)\n");
        }
    } else {
        printf("[Sensor Manager] BNO055 init OK\n");
    }
    
    if (!bmp390_init()) {
        hal_timer_delay_ms(250);
        if (!bmp390_init()) {
            printf("[Sensor Manager] BMP390 init FAILED\n");
            all_ok = false;
        } else {
            printf("[Sensor Manager] BMP390 init OK (retry)\n");
        }
    } else {
        printf("[Sensor Manager] BMP390 init OK\n");
    }
    
    #if ENABLE_RTC
    if (!ds3231_init()) {
        hal_timer_delay_ms(150);
        if (!ds3231_init()) {
            printf("[Sensor Manager] DS3231 init FAILED\n");
            all_ok = false;
        } else {
            printf("[Sensor Manager] DS3231 init OK (retry)\n");
        }
    } else {
        printf("[Sensor Manager] DS3231 init OK\n");
    }
    #endif
    
    // Run the 5-second comprehensive calibration sequence with active LED pattern
    sensor_manager_calibrate_all();
    
    return all_ok;
}

bool sensor_manager_init_recovered(float restored_ground_ref) {
    #if ENABLE_USB_DEBUG
    printf("[Sensor Manager] Rapid in-flight re-initialization (Bypassing 5s pad calibration)...\n");
    #endif

    // 1. Initialize I2C and UART HAL
    hal_i2c_init();
    hal_uart_init();
    gps_nmea_init();
    memset(&gps_state, 0, sizeof(gps_data_t));

    // 2. Fast probe of sensors
    bool all_ok = true;
    #if ENABLE_BACKUP_IMU
    if (!mpu6050_init()) all_ok = false;
    #endif
    if (!bno055_init()) all_ok = false;
    if (!bmp390_init()) all_ok = false;
    #if ENABLE_RTC
    if (!ds3231_init()) all_ok = false;
    #endif

    // 3. Restore ground reference baseline
    ground_alt_ref = restored_ground_ref;
    bmp390_set_reference_pressure(101325.0f);
    bmp390_start_measurement();

    #if ENABLE_USB_DEBUG
    printf("[Sensor Manager] Restored pre-launch ground baseline: %.2f m | Sensors OK: %s\n",
           ground_alt_ref, all_ok ? "YES" : "NO");
    #endif

    return all_ok;
}

void sensor_manager_calibrate_altitude(void) {
    sensor_manager_calibrate_all();
}

void sensor_manager_calibrate_all(void) {
    #if ENABLE_USB_DEBUG
    printf("\n[Sensor Manager] ====================================================\n");
    printf("[Sensor Manager] Starting 5-second sensor calibration sequence...\n");
    printf("[Sensor Manager] Keep vehicle stationary on the pad!\n");
    printf("[Sensor Manager] ====================================================\n");
    #endif

    // Reset reference pressure to standard sea-level (101325.0 Pa)
    bmp390_set_reference_pressure(101325.0f);
    bmp390_start_measurement();
    hal_timer_delay_ms(20);

    initial_alt_sum = 0.0f;
    initial_alt_samples = 0;

    float bno_roll_sum = 0.0f, bno_pitch_sum = 0.0f, bno_yaw_sum = 0.0f;
    float bno_ax_sum = 0.0f, bno_ay_sum = 0.0f, bno_az_sum = 0.0f;
    float bno_gx_sum = 0.0f, bno_gy_sum = 0.0f, bno_gz_sum = 0.0f;
    int bno_samples = 0;

    #if ENABLE_BACKUP_IMU
    float mpu_ax_sum = 0.0f, mpu_ay_sum = 0.0f, mpu_az_sum = 0.0f;
    float mpu_gx_sum = 0.0f, mpu_gy_sum = 0.0f, mpu_gz_sum = 0.0f;
    int mpu_samples = 0;
    #endif

    bmp390_data_t temp_bmp;
    bno055_data_t temp_bno;
    #if ENABLE_BACKUP_IMU
    mpu6050_data_t temp_mpu;
    #endif

    // 100 samples at 50ms intervals = exactly 5000 ms (5.0 seconds)
    const int SAMPLES = 100;
    for (int i = 0; i < SAMPLES; i++) {
        // Dynamic rotating LED pattern during calibration (smooth 6-phase chaser)
        // Changes color every 150ms (every 3 loop iterations)
        int phase = (i / 3) % 6;
        switch (phase) {
            case 0: debug_led_set(true, false, false); break; // Red
            case 1: debug_led_set(true, true, false);  break; // Yellow (Red + Green)
            case 2: debug_led_set(false, true, false); break; // Green
            case 3: debug_led_set(false, true, true);  break; // Cyan (Green + Blue)
            case 4: debug_led_set(false, false, true); break; // Blue
            case 5: debug_led_set(true, false, true);  break; // Magenta (Red + Blue)
        }

        // Print progress every 1 second (every 20 samples)
        #if ENABLE_USB_DEBUG
        if ((i + 1) % 20 == 0) {
            printf("[Sensor Manager] Calibrating... %d / 5 seconds (Samples: BMP=%d, BNO=%d)\n",
                   (i + 1) / 20, initial_alt_samples, bno_samples);
        }
        #endif

        if (bmp390_read(&temp_bmp)) {
            initial_alt_sum += temp_bmp.altitude;
            initial_alt_samples++;
        }

        if (bno055_read(&temp_bno)) {
            bno_roll_sum += temp_bno.roll;
            bno_pitch_sum += temp_bno.pitch;
            bno_yaw_sum += temp_bno.yaw;
            bno_ax_sum += temp_bno.accel_x;
            bno_ay_sum += temp_bno.accel_y;
            bno_az_sum += temp_bno.accel_z;
            bno_gx_sum += temp_bno.gyro_x;
            bno_gy_sum += temp_bno.gyro_y;
            bno_gz_sum += temp_bno.gyro_z;
            bno_samples++;
        }

        #if ENABLE_BACKUP_IMU
        if (mpu6050_read(&temp_mpu)) {
            mpu_ax_sum += temp_mpu.accel_x;
            mpu_ay_sum += temp_mpu.accel_y;
            mpu_az_sum += temp_mpu.accel_z;
            mpu_gx_sum += temp_mpu.gyro_x;
            mpu_gy_sum += temp_mpu.gyro_y;
            mpu_gz_sum += temp_mpu.gyro_z;
            mpu_samples++;
        }
        #endif

        watchdog_update();
        hal_timer_delay_ms(50);
    }

    // 1. Process BMP390 Ground Baseline
    if (initial_alt_samples > 0) {
        ground_alt_ref = initial_alt_sum / (float)initial_alt_samples;
        #if ENABLE_USB_DEBUG
        printf("[Sensor Manager] Ground altitude reference set to: %.2f m (%d samples)\n",
               ground_alt_ref, initial_alt_samples);
        #endif
    } else {
        ground_alt_ref = 0.0f;
        #if ENABLE_USB_DEBUG
        printf("[Sensor Manager] WARNING: Ground altitude calibration failed (0 valid samples), defaulting to 0.0m\n");
        #endif
    }

    // 2. Process BNO055 Tares & Offsets
    if (bno_samples > 0) {
        bno_roll_tare = bno_roll_sum / (float)bno_samples;
        bno_pitch_tare = bno_pitch_sum / (float)bno_samples;
        bno_yaw_tare = bno_yaw_sum / (float)bno_samples;
        bno_ax_offset = bno_ax_sum / (float)bno_samples;
        bno_ay_offset = bno_ay_sum / (float)bno_samples;
        bno_az_offset = bno_az_sum / (float)bno_samples;
        bno_gx_offset = bno_gx_sum / (float)bno_samples;
        bno_gy_offset = bno_gy_sum / (float)bno_samples;
        bno_gz_offset = bno_gz_sum / (float)bno_samples;
        #if ENABLE_USB_DEBUG
        printf("[Sensor Manager] BNO055 Tared (%d samples): Roll=%.2f Pitch=%.2f Yaw=%.2f\n",
               bno_samples, bno_roll_tare, bno_pitch_tare, bno_yaw_tare);
        #endif
    }

    // 3. Process MPU6050
    #if ENABLE_BACKUP_IMU
    if (mpu_samples > 0) {
        mpu_ax_offset = mpu_ax_sum / (float)mpu_samples;
        mpu_ay_offset = mpu_ay_sum / (float)mpu_samples;
        // Z axis experiences 1.0g gravity at rest upright
        mpu_az_offset = (mpu_az_sum / (float)mpu_samples) - 1.0f;
        mpu_gx_offset = mpu_gx_sum / (float)mpu_samples;
        mpu_gy_offset = mpu_gy_sum / (float)mpu_samples;
        mpu_gz_offset = mpu_gz_sum / (float)mpu_samples;
        #if ENABLE_USB_DEBUG
        printf("[Sensor Manager] MPU6050 Calibrated: Gyro offsets=(%.2f, %.2f, %.2f) deg/s\n",
               mpu_gx_offset, mpu_gy_offset, mpu_gz_offset);
        #endif
    }
    #endif

    // 4. Re-initialize state estimators with fresh zero baseline
    kalman_init(0.0f);
    madgwick_init(100.0f, 0.1f);

    // 5. Visual Confirmation:
    // Flash Green 3 times if successful, Flash Red 3 times if degraded
    bool cal_success = (initial_alt_samples >= 20) && (bno_samples >= 20);
    for (int k = 0; k < 3; k++) {
        if (cal_success) {
            debug_led_set(false, true, false); // Green
        } else {
            debug_led_set(true, false, false); // Red
        }
        hal_timer_delay_ms(120);
        debug_led_set(false, false, false); // Off
        hal_timer_delay_ms(120);
    }

    #if ENABLE_USB_DEBUG
    if (cal_success) {
        printf("[Sensor Manager] 5-second calibration SUCCESS (Sensors zeroed & ready).\n\n");
    } else {
        printf("[Sensor Manager] 5-second calibration DEGRADED (Check sensor wiring).\n\n");
    }
    #endif
}

void sensor_manager_set_ground_ref(float ref) {
    ground_alt_ref = ref;
    #if ENABLE_USB_DEBUG
    printf("[Sensor Manager] Injected restored ground altitude reference: %.2f m\n", ground_alt_ref);
    #endif
}

float sensor_manager_get_ground_ref(void) {
    return ground_alt_ref;
}



static int bmp390_fail_count = 0;
static int bno055_fail_count = 0;
static int ds3231_fail_count = 0;
static int bno055_reset_attempts = 0;
static int ds3231_reset_attempts = 0;
static bool sensor_safe_mode = false;

// Deferred reinit flags — set in the 100Hz task, acted on in the 1Hz health task
// to avoid blocking delays in the flight-critical loop
static volatile bool bmp390_needs_reinit = false;
static volatile bool bno055_needs_reinit = false;
static volatile bool ds3231_needs_reinit = false;

static void i2c_bus_reset(void) {
    hal_i2c_deinit();
    hal_timer_delay_ms(10);
    hal_i2c_init();
}

static bool recover_i2c_sensor(const char *sensor_name, bool (*init_sensor)(void),
                               int *reset_attempts) {
    if (sensor_safe_mode) {
        return false;
    }

    if (*reset_attempts >= MAX_I2C_RESET_ATTEMPTS) {
        sensor_safe_mode = true;
        printf("[Sensor Manager] Safe mode entered: maximum I2C reset attempts reached\n");
        return false;
    }

    (*reset_attempts)++;
    printf("[Sensor Manager] I2C bus reset before %s re-init (attempt %d/%d)\n",
           sensor_name, *reset_attempts, MAX_I2C_RESET_ATTEMPTS);
    i2c_bus_reset();

    if (init_sensor()) {
        printf("[Sensor Manager] %s recovery OK\n", sensor_name);
        return true;
    }

    printf("[Sensor Manager] %s recovery FAILED\n", sensor_name);
    if (*reset_attempts >= MAX_I2C_RESET_ATTEMPTS) {
        sensor_safe_mode = true;
        printf("[Sensor Manager] Safe mode entered after %s recovery failed\n", sensor_name);
    }
    return false;
}

// Called from the 1Hz health task — safe to block here EXCEPT during active flight
void sensor_manager_run_deferred_recovery(void) {
    // In active flight, DO NOT block on multi-hundred millisecond sensor resets!
    // The flight computer must keep running at 100Hz and rely on Kalman estimation.
    flight_state_t cur_state = state_machine_get_state();
    if (cur_state >= STATE_POWERED_ASCENT && cur_state <= STATE_DESCENT) {
        return; // Suppress blocking re-initialization during flight
    }

    if (bmp390_needs_reinit) {
        bmp390_needs_reinit = false;
        printf("[Sensor Manager] BMP390 failed consecutively — running deferred re-init\n");
        // bmp390_init contains hal_timer_delay_ms(10) — safe here on pad or landed
        bmp390_init();
    }

    if (bno055_needs_reinit) {
        bno055_needs_reinit = false;
        printf("[Sensor Manager] BNO055 failed consecutively — running deferred re-init\n");
        recover_i2c_sensor("BNO055", bno055_init, &bno055_reset_attempts);
    }

    if (ds3231_needs_reinit) {
        ds3231_needs_reinit = false;
        printf("[Sensor Manager] DS3231 failed consecutively — running deferred re-init\n");
        recover_i2c_sensor("DS3231", ds3231_init, &ds3231_reset_attempts);
    }
}

void sensor_manager_update(sensor_data_t *data) {
    data->timestamp_ms = hal_timer_get_ms();
    data->sensor_status_flags = 0;
    
    // 1. Read BMP390
    bool bmp_ok = bmp390_read(&data->bmp390);
    if (bmp_ok) {
        bmp390_fail_count = 0;
        data->bmp390_ok = true;
        // Compute relative altitude
        data->bmp390.altitude -= ground_alt_ref;
        data->alt_ground_ref = ground_alt_ref;
        data->sensor_status_flags |= (1 << 0);
    } else {
        bmp390_fail_count++;
        // Debounce: only mark sensor offline after 5 consecutive dropped frames (50ms)
        if (bmp390_fail_count >= 5) {
            data->bmp390_ok = false;
        }
        if (bmp390_fail_count >= SENSOR_FAIL_THRESHOLD) {
            bmp390_fail_count = 0;
            bmp390_needs_reinit = true; // Defer — do NOT call bmp390_init() here
        }
    }
    
    // 2. Read BNO055
    bool bno_ok = bno055_read(&data->bno055);
    if (bno_ok) {
        bno055_fail_count = 0;
        bno055_reset_attempts = 0;
        data->bno055_ok = true;
        // Apply calibration offsets / tares
        data->bno055.roll    -= bno_roll_tare;
        data->bno055.pitch   -= bno_pitch_tare;
        data->bno055.yaw     -= bno_yaw_tare;
        if (data->bno055.yaw < 0.0f) {
            data->bno055.yaw += 360.0f;
        } else if (data->bno055.yaw >= 360.0f) {
            data->bno055.yaw -= 360.0f;
        }
        data->bno055.accel_x -= bno_ax_offset;
        data->bno055.accel_y -= bno_ay_offset;
        data->bno055.accel_z -= bno_az_offset;
        data->bno055.gyro_x  -= bno_gx_offset;
        data->bno055.gyro_y  -= bno_gy_offset;
        data->bno055.gyro_z  -= bno_gz_offset;
        data->sensor_status_flags |= (1 << 1);
    } else {
        bno055_fail_count++;
        // Debounce: only mark sensor offline after 5 consecutive dropped frames (50ms)
        if (bno055_fail_count >= 5) {
            data->bno055_ok = false;
        }
        if (bno055_fail_count >= SENSOR_FAIL_THRESHOLD) {
            bno055_fail_count = 0;
            bno055_needs_reinit = true; // Defer
        }
    }
    
    // 3. Read MPU6050 (Backup IMU)
    #if ENABLE_BACKUP_IMU
    data->mpu6050_ok = mpu6050_read(&data->mpu6050);
    if (data->mpu6050_ok) {
        data->mpu6050.accel_x -= mpu_ax_offset;
        data->mpu6050.accel_y -= mpu_ay_offset;
        data->mpu6050.accel_z -= mpu_az_offset;
        data->mpu6050.gyro_x  -= mpu_gx_offset;
        data->mpu6050.gyro_y  -= mpu_gy_offset;
        data->mpu6050.gyro_z  -= mpu_gz_offset;
        data->sensor_status_flags |= (1 << 2);
    }
    #else
    data->mpu6050_ok = false;
    #endif
    
    // 4. Read DS3231 RTC
    #if ENABLE_RTC
    data->ds3231_ok = ds3231_get_time(&data->rtc_time);
    if (data->ds3231_ok) {
        ds3231_fail_count = 0;
        ds3231_reset_attempts = 0;
        data->sensor_status_flags |= (1 << 3);
    } else {
        ds3231_fail_count++;
        if (ds3231_fail_count >= SENSOR_FAIL_THRESHOLD) {
            ds3231_fail_count = 0;
            ds3231_needs_reinit = true; // Defer
        }
    }
    #else
    data->ds3231_ok = false;
    #endif
    
    // 5. Poll GPS UART and update NMEA parser
    // Cap bytes processed per call to prevent stalling the 100Hz flight task
    #if ENABLE_GPS
    int gps_bytes = 0;
    while (gps_bytes < GPS_MAX_BYTES_PER_TICK && hal_uart_has_data(GPS_UART_INST)) {
        char c = (char)hal_uart_read_char(GPS_UART_INST);
        gps_nmea_parse_char(c, &gps_state);
        gps_bytes++;
    }
    data->gps = gps_state;
    data->gps_ok = gps_state.fix;
    if (data->gps_ok) {
        data->sensor_status_flags |= (1 << 4);
    }
    #else
    data->gps_ok = false;
    #endif
    // 6. Automated Failover from Power Stack Backup Sensors
    bool pwr_fresh = (power_stack_data.valid && (hal_timer_get_ms() - power_stack_data.last_received_ms <= 2000));

    // A. Barometer Failover: If BMP390 is down, use Power Stack BMP280
    if (!data->bmp390_ok && pwr_fresh && power_stack_data.bmp280_pressure > 30000.0f) {
        data->bmp390.pressure = power_stack_data.bmp280_pressure;
        data->bmp390.temperature = power_stack_data.bmp280_temp;
        data->bmp390.altitude = power_stack_data.bmp280_altitude - ground_alt_ref;
        data->alt_ground_ref = ground_alt_ref;
        data->bmp390_ok = true; // Seamless failover
        bmp_failover_active = true;
        data->sensor_status_flags |= (1 << 0);
    } else {
        bmp_failover_active = false;
    }

    // B. IMU Failover: If BNO055 is down, use Power Stack MPU6050
    if (!data->bno055_ok && pwr_fresh) {
        data->mpu6050.accel_x = power_stack_data.mpu_ax;
        data->mpu6050.accel_y = power_stack_data.mpu_ay;
        data->mpu6050.accel_z = power_stack_data.mpu_az;
        data->mpu6050.gyro_x  = power_stack_data.mpu_gx;
        data->mpu6050.gyro_y  = power_stack_data.mpu_gy;
        data->mpu6050.gyro_z  = power_stack_data.mpu_gz;
        data->mpu6050_ok = true;
        bno_failover_active = true;
        data->sensor_status_flags |= (1 << 2);
    } else {
        bno_failover_active = false;
    }
}

void sensor_manager_ingest_power_packet(const char *packet_str) {
    if (!packet_str) return;
    float vbat = 0.0f, curr = 0.0f;
    float ax = 0.0f, ay = 0.0f, az = 0.0f;
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;
    float press = 0.0f, temp = 0.0f, alt = 0.0f;

    const char *p = packet_str;
    if (strncmp(p, "$PWR,", 5) == 0 || strncmp(p, "$pwr,", 5) == 0) {
        p += 5;
    }
    int matched = sscanf(p, "%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f",
                         &vbat, &curr, &ax, &ay, &az, &gx, &gy, &gz, &press, &temp, &alt);
    if (matched >= 2) {
        power_stack_data.battery_voltage = vbat;
        power_stack_data.battery_current = curr;
        if (matched >= 8) {
            power_stack_data.mpu_ax = ax;
            power_stack_data.mpu_ay = ay;
            power_stack_data.mpu_az = az;
            power_stack_data.mpu_gx = gx;
            power_stack_data.mpu_gy = gy;
            power_stack_data.mpu_gz = gz;
        }
        if (matched >= 11) {
            power_stack_data.bmp280_pressure = press;
            power_stack_data.bmp280_temp = temp;
            power_stack_data.bmp280_altitude = alt;
        }
        power_stack_data.last_received_ms = hal_timer_get_ms();
        power_stack_data.valid = true;
    }
}

bool sensor_manager_get_power_stack_data(power_stack_data_t *out_pwr) {
    if (!out_pwr) return false;
    *out_pwr = power_stack_data;
    if (!power_stack_data.valid) return false;
    if (hal_timer_get_ms() - power_stack_data.last_received_ms > 2000) {
        return false;
    }
    return true;
}

bool sensor_manager_is_bmp_failover_active(void) {
    return bmp_failover_active;
}

bool sensor_manager_is_bno_failover_active(void) {
    return bno_failover_active;
}

bool sensor_manager_is_safe_mode(void) {
    return sensor_safe_mode;
}

