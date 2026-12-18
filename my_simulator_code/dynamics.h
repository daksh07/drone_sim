#ifndef DYNAMICS_H
#define DYNAMICS_H
#include "quat.h"

/* Conventions (write these in your own words at the top of the real file):
 *   world = NED (z points DOWN), body = FRD (z points DOWN out of the belly)
 *   q rotates body -> world, omega is in the BODY frame
 *   thrust acts along -z_body (up when level), always >= 0           */

typedef struct {
  vec3_t pos;   // world, m
  vec3_t vel;   // world, m/s
  quat_t q;     // body -> world
  vec3_t omega; // body, rad/s
} state_t;

typedef struct {
  double mass;          // kg
  double g;             // m/s^2, positive number
  double Ixx, Iyy, Izz; // diagonal inertia, kg m^2
} params_t;

typedef struct {
  double thrust; // N, total, along -z_body
  vec3_t torque; // N m, body frame
} input_t;

/* Time derivative of the state. dq is NOT a unit quaternion, it is just
 * four numbers that happen to live in a quat_t. */
typedef struct {
  vec3_t dpos;
  vec3_t dvel;
  quat_t dq;
  vec3_t domega;
} deriv_t;

deriv_t dynamics_deriv(state_t s, params_t p, input_t u);
state_t state_advance(state_t s, deriv_t d,
                      double h); // s + h*d, no renormalise
deriv_t deriv_blend(deriv_t k1, deriv_t k2, deriv_t k3, deriv_t k4);
state_t dynamics_step(state_t s, params_t p, input_t u, double dt); // RK4

#endif
