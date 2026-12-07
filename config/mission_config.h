#ifndef MISSION_CONFIG_H
#define MISSION_CONFIG_H

// Launch Detection (Dual Trigger: Acceleration OR Altitude Climb)
#define LAUNCH_ACCEL_THRESHOLD_G   2.5f    // Minimum g force to detect launch
#define LAUNCH_ALTITUDE_CLIMB_M    1.5f    // Minimum climb in meters (relative to pad) to detect launch
#define LAUNCH_CONSECUTIVE_SAMPLES 3       // Number of consecutive samples above threshold (30ms at 100Hz)

// Burnout / Coast Detection
#define BURNOUT_ACCEL_THRESHOLD_G 0.5f    // Deceleration/low-g threshold indicating burnout
#define BURNOUT_CONSECUTIVE_SAMPLES 5

// Apogee Detection (1.0m Fall from Peak OR Negative Velocity)
#define APOGEE_FALL_THRESHOLD_M       1.0f    // Altitude drop from peak to detect apogee (1.0m fall)
#define APOGEE_VELOCITY_THRESHOLD_MS -0.5f    // Velocity threshold indicating descent
#define APOGEE_CONSECUTIVE_SAMPLES    3       // Consecutive samples required (30ms at 100Hz)

// Landing Detection (Touchdown Confirmation)
#define LANDED_ALTITUDE_WINDOW_M     0.7f   // Altitude must return close to starting level (+/- 2.0m from launch pad baseline)
#define LANDED_ALTITUDE_THRESHOLD_M  LANDED_ALTITUDE_WINDOW_M // Alias for backward compatibility
#define LANDED_VELOCITY_THRESHOLD_MS 0.3f   // Max vertical velocity (m/s) indicating stationary rocket on ground
#define LANDED_CONSECUTIVE_SAMPLES   300    // Must remain steady at ground level for 300 samples (3.0 full seconds at 100Hz)

// Recovery Safety Features
#define RECOVERY_DEPLOY_DELAY_MS   0       // 0ms delay: Deploy immediately as soon as apogee is detected
#define RECOVERY_PULSE_DURATION_MS 7000    // Recovery trigger pulse duration (3.0s auto cutoff on GP3)
#define RECOVERY_SAFETY_TIMEOUT_S  30      // Force deployment 30s after drop/launch detection
#define RECOVERY_MIN_ALTITUDE_M    2.5f    // Minimum relative altitude to permit deployment (must exceed 2.5m)

// Emergency Tilt / Orientation Abort (BNO055 Orientation)
#define EMERGENCY_TILT_LIMIT_DEG        50.0f  // Trigger emergency recovery if rocket tilts >= 50 deg from vertical
#define EMERGENCY_TILT_CONSECUTIVE_SAMPLES 5   // 5 consecutive samples (50ms at 100Hz) to filter transients

// Servo Configuration
#define SERVO_ARMED_ANGLE          10      // Angle in degrees for locked/armed state
#define SERVO_DEPLOYED_ANGLE       90      // Angle in degrees for deployed/parachute open state

#endif // MISSION_CONFIG_H