#ifndef ESTIMATOR_H
#define ESTIMATOR_H

#include "quat.h"
#include "sensors.h"

typedef struct {
    quat_t q_est;  /* current fused attitude estimate */
    double alpha;  /* complementary filter blend factor, e.g. 0.98 = trust gyro 98% */
} estimator_t;

void estimator_init(estimator_t *est, double alpha);

/* Fuse one IMU sample into the current attitude estimate. Call once per control tick. */
void estimator_update(estimator_t *est, imu_sample_t sample, double dt);

#endif
