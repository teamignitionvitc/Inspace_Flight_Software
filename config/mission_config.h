#ifndef MISSION_CONFIG_H
#define MISSION_CONFIG_H

// Launch Detection
#define LAUNCH_ACCEL_THRESHOLD_G  2.5f    // Minimum g force to detect launch
#define LAUNCH_CONSECUTIVE_SAMPLES 3      // Number of consecutive samples above threshold

// Burnout / Coast Detection
#define BURNOUT_ACCEL_THRESHOLD_G 0.5f    // Deceleration/low-g threshold indicating burnout
#define BURNOUT_CONSECUTIVE_SAMPLES 5

// Apogee Detection
#define APOGEE_VELOCITY_THRESHOLD_MS -0.5f // Velocity threshold indicating descent
#define APOGEE_CONSECUTIVE_SAMPLES 5       // Consecutive negative velocity estimations required

// Landing Detection
#define LANDED_VELOCITY_THRESHOLD_MS 0.3f  // Max velocity to consider landed
#define LANDED_ALTITUDE_THRESHOLD_M  10.0f // Altitude near ground level (relative to launch-pad)
#define LANDED_CONSECUTIVE_SAMPLES  50      // Required consecutive samples (at 100Hz = 500ms)

// Recovery Safety Features
#define RECOVERY_DEPLOY_DELAY_MS   500     // 500ms delay after apogee detection before deployment
#define RECOVERY_SAFETY_TIMEOUT_S  30      // Force deployment 30s after drop/launch detection
#define RECOVERY_MIN_ALTITUDE_M    30.0f   // Minimum relative altitude to permit deployment (safety check)

// Servo Configuration
#define SERVO_ARMED_ANGLE          10      // Angle in degrees for locked/armed state
#define SERVO_DEPLOYED_ANGLE       90      // Angle in degrees for deployed/parachute open state

#endif // MISSION_CONFIG_H