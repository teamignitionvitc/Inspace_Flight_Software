#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

#include <stdint.h>

typedef struct {
    // State vector [Altitude (m), Velocity (m/s)]
    float state[2];
    
    // Error covariance matrix (2x2)
    float P[2][2];
    
    // Process noise covariance
    float Q_accel; 
    
    // Measurement noise covariance
    float R_baro;  
} kalman_filter_t;

void kalman_filter_init(kalman_filter_t* kf, float initial_altitude);

// Predict step (called at high frequency with IMU data)
void kalman_filter_predict(kalman_filter_t* kf, float accel_mps2, float dt_sec);

// Update step (called when new Barometer data is available)
void kalman_filter_update(kalman_filter_t* kf, float measured_alt_m);

#endif // KALMAN_FILTER_H