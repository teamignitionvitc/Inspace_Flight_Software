#ifndef MISSION_CONFIG_H
#define MISSION_CONFIG_H

// Recovery Parameters
#define MISSION_DROGUE_DEPLOY_OFFSET_M  -5.0f   // Deploy 5m below apogee apex
#define MISSION_MAIN_DEPLOY_ALT_AGL_M   300.0f  // Main parachute deployment altitude
#define MISSION_PYRO_FIRE_DURATION_MS   2000    // E-match activation time

// Event Detection Thresholds
#define MISSION_LAUNCH_ACCEL_THRESH_G   2.5f
#define MISSION_LAUNCH_ALT_THRESH_M     15.0f
#define MISSION_BURNOUT_VEL_DECAY       -9.81f  // Expecting roughly -1G after burnout

// Environmental Constants
#define MISSION_SEA_LEVEL_PRESSURE_PA   101325.0f
#define MISSION_GRAVITY_MPS2            9.80665f

// Actuator Limits
#define MISSION_SERVO_MAX_ANGLE_DEG     15.0f

#endif // MISSION_CONFIG_H