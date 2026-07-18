#ifndef MADGWICK_H
#define MADGWICK_H

void madgwick_init(float sample_freq, float beta);
void madgwick_update_6dof(float ax, float ay, float az, float gx_rads, float gy_rads, float gz_rads);
void madgwick_get_quaternion(float *q0, float *q1, float *q2, float *q3);
void madgwick_get_euler(float *roll, float *pitch, float *yaw);

#endif // MADGWICK_H
