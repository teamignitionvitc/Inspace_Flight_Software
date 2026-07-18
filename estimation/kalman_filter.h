#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

void kalman_init(float initial_altitude);
void kalman_predict(float accel_meas, float dt);
void kalman_update(float baro_alt);

float kalman_get_altitude(void);
float kalman_get_velocity(void);
float kalman_get_bias(void);

#endif // KALMAN_FILTER_H