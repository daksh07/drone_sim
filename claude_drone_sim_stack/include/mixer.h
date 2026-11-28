#ifndef MIXER_H
#define MIXER_H

#include "quat.h"
#include "dynamics.h"

/*
 * Inverts the thrust/torque -> per-motor-thrust relationship defined in dynamics.c's
 * compute_thrust_torque(). Given a desired total thrust and body torque, solves for
 * the 4 individual motor thrust commands (Newtons), then clips to [0, max].
 */
void mixer_compute(double thrust_total, vec3_t torque, const drone_params_t *p,
                    double motor_cmd_out[4]);

#endif
