#include "kalman_filter.h"

void kalman_filter_init(kalman_filter_t* kf, float initial_altitude) {
    kf->state[0] = initial_altitude;
    kf->state[1] = 0.0f;

    // Initial confidence (uncertain)
    kf->P[0][0] = 10.0f; 
    kf->P[0][1] = 0.0f;
    kf->P[1][0] = 0.0f;
    kf->P[1][1] = 10.0f;

    // Tuning parameters
    kf->Q_accel = 0.1f;  // Variance of acceleration process noise
    kf->R_baro = 2.0f;   // Variance of barometer measurement noise
}

void kalman_filter_predict(kalman_filter_t* kf, float accel_mps2, float dt_sec) {
    // State Transition:
    // pos = pos + vel*dt + 0.5*accel*dt^2
    // vel = vel + accel*dt
    kf->state[0] += kf->state[1] * dt_sec + 0.5f * accel_mps2 * dt_sec * dt_sec;
    kf->state[1] += accel_mps2 * dt_sec;

    // Covariance Update: P = F * P * F^T + Q
    float dt2 = dt_sec * dt_sec;
    float dt3 = dt2 * dt_sec;
    float dt4 = dt3 * dt_sec;

    kf->P[0][0] += dt_sec * (kf->P[1][0] + kf->P[0][1]) + dt2 * kf->P[1][1] + (0.25f * dt4 * kf->Q_accel);
    kf->P[0][1] += dt_sec * kf->P[1][1] + (0.5f * dt3 * kf->Q_accel);
    kf->P[1][0] += dt_sec * kf->P[1][1] + (0.5f * dt3 * kf->Q_accel);
    kf->P[1][1] += dt2 * kf->Q_accel;
}

void kalman_filter_update(kalman_filter_t* kf, float measured_alt_m) {
    // Innovation
    float y = measured_alt_m - kf->state[0];
    
    // Innovation covariance
    float S = kf->P[0][0] + kf->R_baro;
    
    // Kalman Gain
    float K[2] = { kf->P[0][0] / S, kf->P[1][0] / S };

    // State Update
    kf->state[0] += K[0] * y;
    kf->state[1] += K[1] * y;

    // Covariance Update: P = (I - K*H) * P
    float P00_temp = kf->P[0][0];
    float P01_temp = kf->P[0][1];

    kf->P[0][0] -= K[0] * P00_temp;
    kf->P[0][1] -= K[0] * P01_temp;
    kf->P[1][0] -= K[1] * P00_temp;
    kf->P[1][1] -= K[1] * P01_temp;
}