#include "kalman_filter.h"

// State variables
static float x_alt = 0.0f;
static float x_vel = 0.0f;
static float x_bias = 0.0f;

// Covariance matrix P (symmetric, initialized as diagonal)
static float P00 = 10.0f;
static float P01 = 0.0f;
static float P02 = 0.0f;
static float P11 = 10.0f;
static float P12 = 0.0f;
static float P22 = 1.0f;

// Process noise parameters
static const float Q_alt = 0.05f;
static const float Q_vel = 0.10f;
static const float Q_bias = 0.002f;

// Measurement noise (baro variance)
static const float R_alt = 0.40f;

void kalman_init(float initial_altitude) {
    x_alt = initial_altitude;
    x_vel = 0.0f;
    x_bias = 0.0f;
    
    P00 = 10.0f; P01 = 0.0f; P02 = 0.0f;
    P11 = 10.0f; P12 = 0.0f;
    P22 = 1.0f;
}

void kalman_predict(float accel_meas, float dt) {
    // 1. State prediction
    float accel_est = accel_meas - x_bias;
    x_alt = x_alt + (x_vel * dt) + (0.5f * accel_est * dt * dt);
    x_vel = x_vel + (accel_est * dt);
    // bias is modeled as constant (with process noise)
    
    // 2. Covariance prediction: P = F * P * F^T + Q
    // F is:
    // [  1    dt   -0.5*dt^2 ]
    // [  0    1       -dt    ]
    // [  0    0         1    ]
    
    float dt2 = dt * dt;
    float h_dt2 = 0.5f * dt2;
    
    // Intermediate variables for F * P
    float FP00 = P00 + dt * P01 - h_dt2 * P02;
    float FP01 = P01 + dt * P11 - h_dt2 * P12;
    float FP02 = P02 + dt * P12 - h_dt2 * P22;
    
    float FP10 = P01 - dt * P02;
    float FP11 = P11 - dt * P12;
    float FP12 = P12 - dt * P22;
    
    float FP20 = P02;
    float FP21 = P12;
    float FP22 = P22;
    
    // P_new = FP * F^T + Q
    P00 = FP00 + dt * FP01 - h_dt2 * FP02 + Q_alt;
    P01 = FP01 - dt * FP02;
    P02 = FP02;
    
    P11 = FP11 - dt * FP12 + Q_vel;
    P12 = FP12;
    
    P22 = FP22 + Q_bias;
}

void kalman_update(float baro_alt) {
    // 1. Innovation / Measurement Residual
    float y = baro_alt - x_alt;
    
    // 2. Innovation Covariance: S = H * P * H^T + R
    // H is [1, 0, 0]
    float S = P00 + R_alt;
    
    // 3. Kalman Gain: K = P * H^T * S^-1
    float K0 = P00 / S;
    float K1 = P01 / S;
    float K2 = P02 / S;
    
    // 4. State Update
    x_alt += K0 * y;
    x_vel += K1 * y;
    x_bias += K2 * y;
    
    // 5. Covariance Update: P = (I - K * H) * P
    // P00 = (1 - K0) * P00
    // P01 = (1 - K0) * P01
    // P02 = (1 - K0) * P02
    // P11 = P11 - K1 * P01
    // P12 = P12 - K1 * P02
    // P22 = P22 - K2 * P02
    P00 = (1.0f - K0) * P00;
    P01 = (1.0f - K0) * P01;
    P02 = (1.0f - K0) * P02;
    P11 = P11 - K1 * P01;
    P12 = P12 - K1 * P02;
    P22 = P22 - K2 * P02;
}

float kalman_get_altitude(void) {
    return x_alt;
}

float kalman_get_velocity(void) {
    return x_vel;
}

float kalman_get_bias(void) {
    return x_bias;
}