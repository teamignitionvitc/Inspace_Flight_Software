#ifndef MPU6050_H
#define MPU6050_H

#include <stdbool.h>

typedef struct {
    float accel_x; // in g
    float accel_y; // in g
    float accel_z; // in g
    float gyro_x;  // in deg/s
    float gyro_y;  // in deg/s
    float gyro_z;  // in deg/s
    float temp;    // in °C
} mpu6050_data_t;

bool mpu6050_init(void);
bool mpu6050_read(mpu6050_data_t *data);

#endif // MPU6050_H
