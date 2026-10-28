#include "kalman_filter.h"
#include <math.h>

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
    // 0. Sanitize input acceleration: reject NaN, Inf, and clamp to physical rocket bounds
    if (isnan(accel_meas) || isinf(accel_meas)) {
        accel_meas = 0.0f;
    }
    // Limit acceleration between -100 m/s^2 (~-10g) and +250 m/s^2 (+25g)
    if (accel_meas > 250.0f) accel_meas = 250.0f;
    if (accel_meas < -100.0f) accel_meas = -100.0f;

    // 1. State prediction
    float accel_est = accel_meas - x_bias;
    x_alt = x_alt + (x_vel * dt) + (0.5f * accel_est * dt * dt);
    x_vel = x_vel + (accel_est * dt);

    // Prevent negative runaway altitude from integration errors
    if (x_alt < -10.0f) x_alt = -10.0f;
    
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
    // 0. Sanitize measurement input
    if (isnan(baro_alt) || isinf(baro_alt)) {
        return;
    }

    // 1. Innovation / Measurement Residual
    float y = baro_alt - x_alt;

    // Outlier rejection (chi-square gate): If barometric altitude jumps by > 35m in 10ms,
    // reject the single-frame glitch to protect the filter state
    if (fabsf(y) > 35.0f && fabsf(x_vel) < 40.0f) {
        return;
    }
    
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

    // Bound bias to physically realistic accelerometer zero offsets [-5, +5] m/s^2
    if (x_bias > 5.0f) x_bias = 5.0f;
    if (x_bias < -5.0f) x_bias = -5.0f;
    if (x_alt < -10.0f) x_alt = -10.0f;
    
    // 5. Covariance Update: Joseph form P = (I-KH)*P*(I-KH)^T + K*R*K^T
    // More numerically stable than simplified P = (I-KH)*P
    // With H = [1, 0, 0], (I-KH) = diag([1-K0, 1, 1]) with off-diag terms
    float IKH00 = 1.0f - K0;
    // (I-KH) is:
    // [ 1-K0   -K0*0   -K0*0 ]     [ 1-K0  0   0 ]
    // [ -K1*1   1-K1*0  ...  ]  =  [ -K1   1   0 ]
    // [ -K2*1   0       1    ]     [ -K2   0   1 ]

    // Compute (I-KH)*P
    float T00 = IKH00 * P00;
    float T01 = IKH00 * P01;
    float T02 = IKH00 * P02;
    float T10 = -K1 * P00 + P01;
    float T11 = -K1 * P01 + P11;
    float T12 = -K1 * P02 + P12;
    float T20 = -K2 * P00 + P02;
    float T22 = -K2 * P02 + P22;

    // Compute T * (I-KH)^T  (symmetric result, only upper triangle needed)
    P00 = T00 * IKH00 + K0 * R_alt * K0;
    P01 = T01 * IKH00 - T00 * K1;
    P02 = T02 * IKH00 - T00 * K2;
    P11 = T10 * (-K1) + T11 + K1 * K1 * R_alt;
    P12 = T10 * (-K2) + T12 + K1 * K2 * R_alt;
    P22 = T20 * (-K2) + T22 + K2 * K2 * R_alt;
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