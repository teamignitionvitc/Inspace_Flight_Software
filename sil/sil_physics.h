#ifndef SIL_PHYSICS_H
#define SIL_PHYSICS_H

#include <stdbool.h>
#include <stdint.h>
#include "middleware/sensor_manager.h"

// ============================================================
// Rocket & Environment Physical Constants
// ============================================================
#define SIL_DRY_MASS_KG          0.850f   // Dry mass without motor propellant (kg)
#define SIL_PROP_MASS_KG         0.065f   // Motor propellant mass (kg)
#define SIL_MOTOR_BURN_TIME_S    1.80f    // Motor burn time (s)
#define SIL_MOTOR_PEAK_THRUST_N  62.0f    // Peak thrust at ignition spike (N)
#define SIL_MOTOR_AVG_THRUST_N   38.0f    // Average sustained thrust (N)

#define SIL_ROCKET_DIAMETER_M    0.060f   // 60mm diameter fuselage
#define SIL_ROCKET_CD_POWERED    0.42f    // Drag coeff during powered ascent
#define SIL_ROCKET_CD_COAST      0.46f    // Drag coeff during unpowered coast
#define SIL_CHUTE_DIAMETER_M     0.60f    // 60cm parachute canopy diameter
#define SIL_CHUTE_CD             1.50f    // Parachute drag coefficient

#define SIL_GRAVITY              9.80665f // Standard gravitational acceleration (m/s^2)
#define SIL_SEA_LEVEL_PRESS_PA   101325.0f// Sea level atmospheric pressure (Pa)
#define SIL_SEA_LEVEL_TEMP_K     288.15f  // Sea level temperature (K = 15°C)
#define SIL_TEMP_LAPSE_RATE      0.0065f  // Temperature lapse rate (K/m)
#define SIL_AIR_GAS_CONST        287.058f // Specific gas constant for dry air (J/(kg·K))

// ============================================================
// True Physical State Representation (Ground Truth)
// ============================================================
typedef struct {
    double time_s;            // Current simulation time in seconds
    double altitude_m;        // True altitude above launch pad (m)
    double velocity_ms;       // True vertical velocity (m/s)
    double accel_ms2;         // True net acceleration (m/s^2)
    double accel_g;           // True net acceleration in g
    double mass_kg;           // Current vehicle mass (kg)
    double thrust_n;          // Current instantaneous motor thrust (N)
    double drag_n;            // Current aerodynamic drag force (N)
    
    // Atmospheric state
    double air_pressure_pa;   // True ambient static pressure (Pa)
    double air_density_kgm3;  // True ambient air density (kg/m^3)
    double air_temp_c;        // True ambient temperature (°C)

    // Orientation & angular dynamics
    double roll_deg;
    double pitch_deg;
    double yaw_deg;
    double gyro_z_degs;

    // GPS location
    double latitude_deg;
    double longitude_deg;

    // Flight flags
    bool motor_ignited;
    bool motor_burned_out;
    bool apogee_reached;
    bool parachute_inflated;
    bool touched_down;
} sil_true_state_t;

// ============================================================
// Public SIL Physics API
// ============================================================
void sil_physics_init(double initial_altitude_m);
void sil_physics_step(double dt_s, bool parachute_deployed_cmd);
void sil_physics_ignite_motor(void);
const sil_true_state_t* sil_physics_get_true_state(void);

// Sensor emulators (sample physics state and inject noise/bias at real hardware rates)
void sil_sensors_update(uint32_t current_time_ms, sensor_data_t *out_data);

#endif // SIL_PHYSICS_H
