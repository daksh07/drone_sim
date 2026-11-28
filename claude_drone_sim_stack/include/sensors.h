#ifndef SENSORS_H
#define SENSORS_H

#include "quat.h"
#include "dynamics.h"

/* One simulated IMU reading. */
typedef struct {
    vec3_t gyro;   /* rad/s, body frame - angular rate */
    vec3_t accel;  /* m/s^2, body frame - specific force ("which way is down") */
} imu_sample_t;

typedef struct {
    double gyro_noise_std;      /* rad/s, stddev of fast zero-mean gyro noise */
    double gyro_bias_walk_std;  /* rad/s, stddev of per-second random-walk bias drift */
    vec3_t gyro_bias;           /* current accumulated bias - mutable state, starts at 0 */
    double accel_noise_std;     /* m/s^2, stddev of accelerometer noise */
} sensor_params_t;

void sensor_params_default(sensor_params_t *sp);

/* Box-Muller Gaussian RNG helper - provided, you don't need to touch this. */
double gaussian_noise(double std_dev);

/* Simulate one IMU sample from the true simulator state. This is where TODOs live. */
imu_sample_t sensor_sample_imu(const drone_state_t *state, const drone_params_t *params,
                                sensor_params_t *sp, double dt);

#endif
