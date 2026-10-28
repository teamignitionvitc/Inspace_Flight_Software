#include "sil_physics.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static sil_true_state_t sim_state;
static double motor_start_time_s = -1.0;

// Base pad geographic coordinates (e.g. launch test site)
static const double PAD_LATITUDE  = 12.971598; // deg N
static const double PAD_LONGITUDE = 77.594566; // deg E
static const double PAD_ALTITUDE  = 920.0;     // MSL altitude of pad (m)

// Internal sensor scheduling timestamps
static uint32_t last_bmp_time_ms = 0;
static uint32_t last_imu_time_ms = 0;
static uint32_t last_gps_time_ms = 0;
static uint32_t last_rtc_time_ms = 0;

// Box-Muller Gaussian Noise Generator
static double gaussian_noise(double mean, double stddev) {
    static bool have_spare = false;
    static double spare;
    if (have_spare) {
        have_spare = false;
        return mean + stddev * spare;
    }
    have_spare = true;
    double u, v, s;
    do {
        u = ((double)rand() / RAND_MAX) * 2.0 - 1.0;
        v = ((double)rand() / RAND_MAX) * 2.0 - 1.0;
        s = u * u + v * v;
    } while (s >= 1.0 || s == 0.0);
    s = sqrt(-2.0 * log(s) / s);
    spare = v * s;
    return mean + stddev * (u * s);
}

void sil_physics_init(double initial_altitude_m) {
    memset(&sim_state, 0, sizeof(sim_state));
    sim_state.time_s = 0.0;
    sim_state.altitude_m = initial_altitude_m;
    sim_state.velocity_ms = 0.0;
    sim_state.accel_ms2 = 0.0;
    sim_state.accel_g = 0.0;
    sim_state.mass_kg = SIL_DRY_MASS_KG + SIL_PROP_MASS_KG;
    sim_state.thrust_n = 0.0;
    sim_state.drag_n = 0.0;

    sim_state.air_pressure_pa = SIL_SEA_LEVEL_PRESS_PA;
    sim_state.air_density_kgm3 = 1.225;
    sim_state.air_temp_c = 15.0;

    sim_state.roll_deg = 0.0;
    sim_state.pitch_deg = 0.0;
    sim_state.yaw_deg = 0.0;
    sim_state.gyro_z_degs = 0.0;

    sim_state.latitude_deg = PAD_LATITUDE;
    sim_state.longitude_deg = PAD_LONGITUDE;

    sim_state.motor_ignited = false;
    sim_state.motor_burned_out = false;
    sim_state.apogee_reached = false;
    sim_state.parachute_inflated = false;
    sim_state.touched_down = false;

    motor_start_time_s = -1.0;
    last_bmp_time_ms = 0;
    last_imu_time_ms = 0;
    last_gps_time_ms = 0;
    last_rtc_time_ms = 0;
}

void sil_physics_ignite_motor(void) {
    if (!sim_state.motor_ignited) {
        sim_state.motor_ignited = true;
        motor_start_time_s = sim_state.time_s;
    }
}

const sil_true_state_t* sil_physics_get_true_state(void) {
    return &sim_state;
}

void sil_physics_step(double dt_s, bool parachute_deployed_cmd) {
    sim_state.time_s += dt_s;

    // Check parachute inflation
    if (parachute_deployed_cmd && !sim_state.parachute_inflated) {
        sim_state.parachute_inflated = true;
    }

    // 1. Atmosphere Model (US Standard Atmosphere 1976)
    double abs_alt = PAD_ALTITUDE + sim_state.altitude_m;
    double temp_k = SIL_SEA_LEVEL_TEMP_K - (SIL_TEMP_LAPSE_RATE * abs_alt);
    if (temp_k < 216.65) temp_k = 216.65; // Tropopause limit
    sim_state.air_temp_c = temp_k - 273.15;

    // Hypsometric formula
    sim_state.air_pressure_pa = SIL_SEA_LEVEL_PRESS_PA * 
        pow(1.0 - (SIL_TEMP_LAPSE_RATE * abs_alt / SIL_SEA_LEVEL_TEMP_K), 5.25588);
    sim_state.air_density_kgm3 = sim_state.air_pressure_pa / (SIL_AIR_GAS_CONST * temp_k);

    // 2. Motor Thrust Curve & Mass Depletion
    sim_state.thrust_n = 0.0;
    if (sim_state.motor_ignited && !sim_state.motor_burned_out) {
        double burn_t = sim_state.time_s - motor_start_time_s;
        if (burn_t <= SIL_MOTOR_BURN_TIME_S) {
            // Propellant mass decreases linearly with burn time
            double burn_frac = burn_t / SIL_MOTOR_BURN_TIME_S;
            sim_state.mass_kg = SIL_DRY_MASS_KG + (SIL_PROP_MASS_KG * (1.0 - burn_frac));

            // Realistic thrust curve profile:
            // 0 - 0.08s: Ignition spike up to 62N
            // 0.08s - 1.60s: Sustained steady burn ~38N
            // 1.60s - 1.80s: Linear decay to 0N
            if (burn_t < 0.08) {
                sim_state.thrust_n = (burn_t / 0.08) * SIL_MOTOR_PEAK_THRUST_N;
            } else if (burn_t < 1.60) {
                sim_state.thrust_n = SIL_MOTOR_AVG_THRUST_N;
            } else {
                double tail_frac = (burn_t - 1.60) / 0.20;
                sim_state.thrust_n = SIL_MOTOR_AVG_THRUST_N * (1.0 - tail_frac);
            }
        } else {
            sim_state.motor_burned_out = true;
            sim_state.mass_kg = SIL_DRY_MASS_KG;
            sim_state.thrust_n = 0.0;
        }
    }

    // 3. Aerodynamic Drag Model
    double v = sim_state.velocity_ms;
    double cd_a = 0.0;

    if (sim_state.parachute_inflated) {
        // Parachute canopy drag
        double chute_area = M_PI * pow(SIL_CHUTE_DIAMETER_M / 2.0, 2);
        cd_a = SIL_CHUTE_CD * chute_area;
    } else {
        // Airframe drag
        double rocket_area = M_PI * pow(SIL_ROCKET_DIAMETER_M / 2.0, 2);
        double cd = (sim_state.thrust_n > 0.0) ? SIL_ROCKET_CD_POWERED : SIL_ROCKET_CD_COAST;
        cd_a = cd * rocket_area;
    }

    // Aerodynamic drag opposes velocity vector: F_d = 0.5 * rho * v * |v| * CdA
    sim_state.drag_n = 0.5 * sim_state.air_density_kgm3 * v * fabs(v) * cd_a;

    // 4. Equation of Motion (1D Vertical Flight Dynamics)
    double f_gravity = sim_state.mass_kg * SIL_GRAVITY;
    double f_net = sim_state.thrust_n - sim_state.drag_n - f_gravity;

    // Ground constraint (rocket resting on launch rail)
    if (sim_state.altitude_m <= 0.0 && f_net < 0.0 && !sim_state.motor_ignited) {
        sim_state.altitude_m = 0.0;
        sim_state.velocity_ms = 0.0;
        sim_state.accel_ms2 = 0.0;
        sim_state.accel_g = 0.0;
        return;
    }

    sim_state.accel_ms2 = f_net / sim_state.mass_kg;
    sim_state.accel_g = sim_state.accel_ms2 / SIL_GRAVITY;

    // Integrate velocity and altitude (Symplectic Euler)
    sim_state.velocity_ms += sim_state.accel_ms2 * dt_s;
    sim_state.altitude_m += sim_state.velocity_ms * dt_s;

    // Detect apogee transition
    if (sim_state.velocity_ms <= 0.0 && !sim_state.apogee_reached && sim_state.altitude_m > 10.0) {
        sim_state.apogee_reached = true;
    }

    // Detect touchdown
    if (sim_state.altitude_m <= 0.0 && sim_state.apogee_reached) {
        sim_state.altitude_m = 0.0;
        sim_state.velocity_ms = 0.0;
        sim_state.accel_ms2 = 0.0;
        sim_state.accel_g = 0.0;
        sim_state.touched_down = true;
    }

    // 5. Angular & GPS Dynamics
    if (sim_state.thrust_n > 0.0) {
        // Rocket spin-stabilization roll (~1.5 rad/s) + engine vibration
        sim_state.roll_deg += 45.0 * dt_s;
        if (sim_state.roll_deg >= 360.0) sim_state.roll_deg -= 360.0;
        sim_state.pitch_deg = 0.8 * sin(sim_state.time_s * 4.0); // Slight weathercocking
        sim_state.yaw_deg   = 0.5 * cos(sim_state.time_s * 4.0);
        sim_state.gyro_z_degs = 45.0;
    } else if (!sim_state.touched_down) {
        sim_state.roll_deg += 10.0 * dt_s;
        if (sim_state.roll_deg >= 360.0) sim_state.roll_deg -= 360.0;
        sim_state.gyro_z_degs = 10.0;
    }

    // Slight wind drift on GPS position (~2 m/s east drift)
    if (sim_state.altitude_m > 0.0) {
        sim_state.longitude_deg += (0.000015 * dt_s); // ~1.5m east per second
    }
}

// ============================================================
// Realistic Hardware-Rate Sensor Emulators
// ============================================================
void sil_sensors_update(uint32_t current_time_ms, sensor_data_t *data) {
    data->timestamp_ms = current_time_ms;
    data->sensor_status_flags = 0;

    // ------------------------------------------------------------
    // 1. BMP390 Barometer (Updated at 100 Hz / 10ms)
    // ------------------------------------------------------------
    if (current_time_ms - last_bmp_time_ms >= 10) {
        last_bmp_time_ms = current_time_ms;

        data->bmp390_ok = true;
        // Inject pressure noise (standard deviation ~1.2 Pa ~= 10cm noise)
        double noise_pa = gaussian_noise(0.0, 1.2);
        data->bmp390.pressure = (float)(sim_state.air_pressure_pa + noise_pa);
        data->bmp390.temperature = (float)(sim_state.air_temp_c + gaussian_noise(0.0, 0.15));

        // True MSL altitude from standard sea-level reference pressure (101325 Pa)
        // 44330.0 * (1.0 - pow(P / 101325.0, 0.190294957))
        double baro_msl = 44330.0 * (1.0 - pow(data->bmp390.pressure / SIL_SEA_LEVEL_PRESS_PA, 0.190294957));
        data->bmp390.altitude = (float)baro_msl;
        data->sensor_status_flags |= (1 << 0);
    }

    // ------------------------------------------------------------
    // 2. BNO055 Primary IMU (Updated at 100 Hz / 10ms)
    // ------------------------------------------------------------
    if (current_time_ms - last_imu_time_ms >= 10) {
        last_imu_time_ms = current_time_ms;

        data->bno055_ok = true;
        // Linear acceleration (gravity subtracted internally by BNO055 fusion)
        // Add motor combustion vibration if thrusting
        double vibration_ms2 = 0.0;
        if (sim_state.thrust_n > 0.0) {
            vibration_ms2 = gaussian_noise(0.0, 2.5); // ~0.25g broadband combustion noise
        }
        double accel_noise = gaussian_noise(0.0, 0.15); // Sensor white noise

        data->bno055.accel_x = (float)gaussian_noise(0.0, 0.08);
        data->bno055.accel_y = (float)gaussian_noise(0.0, 0.08);
        data->bno055.accel_z = (float)(sim_state.accel_ms2 + vibration_ms2 + accel_noise);

        // Attitude & Gyro
        data->bno055.roll  = (float)(sim_state.roll_deg  + gaussian_noise(0.0, 0.1));
        data->bno055.pitch = (float)(sim_state.pitch_deg + gaussian_noise(0.0, 0.1));
        data->bno055.yaw   = (float)(sim_state.yaw_deg   + gaussian_noise(0.0, 0.1));
        data->bno055.gyro_x = (float)gaussian_noise(0.0, 0.2);
        data->bno055.gyro_y = (float)gaussian_noise(0.0, 0.2);
        data->bno055.gyro_z = (float)(sim_state.gyro_z_degs + gaussian_noise(0.0, 0.2));

        data->sensor_status_flags |= (1 << 1);

        // --------------------------------------------------------
        // 3. MPU6050 Backup IMU (Updated at 100 Hz / 10ms)
        // --------------------------------------------------------
        data->mpu6050_ok = true;
        // MPU6050 accelerometer senses total acceleration in g including +1.0g gravity
        double mpu_vibe_g = vibration_ms2 / SIL_GRAVITY;
        data->mpu6050.accel_x = (float)gaussian_noise(0.0, 0.015);
        data->mpu6050.accel_y = (float)gaussian_noise(0.0, 0.015);
        data->mpu6050.accel_z = (float)(sim_state.accel_g + 1.0 + mpu_vibe_g + gaussian_noise(0.0, 0.02));
        data->mpu6050.gyro_x  = data->bno055.gyro_x;
        data->mpu6050.gyro_y  = data->bno055.gyro_y;
        data->mpu6050.gyro_z  = data->bno055.gyro_z;
        data->mpu6050.temp    = (float)sim_state.air_temp_c;

        data->sensor_status_flags |= (1 << 2);
    }

    // ------------------------------------------------------------
    // 4. GPS / GNSS Receiver (Updated at 5 Hz / 200ms)
    // ------------------------------------------------------------
    if (current_time_ms - last_gps_time_ms >= 200) {
        last_gps_time_ms = current_time_ms;

        data->gps_ok = true;
        data->gps.fix = true;
        data->gps.sats_count = 11;
        // Inject small GPS positioning jitter (+/- 1.5m)
        data->gps.latitude  = (float)(sim_state.latitude_deg  + gaussian_noise(0.0, 0.00001));
        data->gps.longitude = (float)(sim_state.longitude_deg + gaussian_noise(0.0, 0.00001));
        data->gps.altitude  = (float)(PAD_ALTITUDE + sim_state.altitude_m + gaussian_noise(0.0, 1.2));

        data->sensor_status_flags |= (1 << 4);
    }

    // ------------------------------------------------------------
    // 5. DS3231 RTC (Updated at 1 Hz / 1000ms)
    // ------------------------------------------------------------
    if (current_time_ms - last_rtc_time_ms >= 1000) {
        last_rtc_time_ms = current_time_ms;

        data->ds3231_ok = true;
        uint32_t total_sec = current_time_ms / 1000;
        data->rtc_time.second = total_sec % 60;
        data->rtc_time.minute = (total_sec / 60) % 60;
        data->rtc_time.hour   = (total_sec / 3600) % 24;
        data->rtc_time.date   = 8;
        data->rtc_time.month  = 10;
        data->rtc_time.year   = 26;

        data->sensor_status_flags |= (1 << 3);
    }
}
