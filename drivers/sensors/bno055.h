#ifndef BNO055_H
#define BNO055_H

#include <stdbool.h>

typedef struct {
    float roll;       // degrees
    float pitch;      // degrees
    float yaw;        // degrees
    float q_w;        // Quaternion W
    float q_x;        // Quaternion X
    float q_y;        // Quaternion Y
    float q_z;        // Quaternion Z
    float accel_x;    // m/s^2 (linear acceleration without gravity)
    float accel_y;    // m/s^2
    float accel_z;    // m/s^2
    float gyro_x;     // deg/s
    float gyro_y;     // deg/s
    float gyro_z;     // deg/s
} bno055_data_t;

bool bno055_init(void);
bool bno055_read(bno055_data_t *data);

#endif // BNO055_H
