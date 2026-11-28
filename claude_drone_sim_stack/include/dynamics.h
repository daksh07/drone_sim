#ifndef DYNAMICS_H
#define DYNAMICS_H

#include "quat.h"

/*
 * Rigid-body quadrotor physics model. This IS your simulator/plant.
 * The flight controller you write treats this as "the real world" -
 * it only sees sensor outputs (see sensors.h) and sends motor commands.
 */

typedef struct {
    /* Physical parameters (edit these to model a different airframe) */
    double mass;        /* kg */
    double Ixx, Iyy, Izz; /* kg*m^2, diagonal inertia (symmetric quad assumption) */
    double arm_len;      /* meters, center to motor */
    double kf;           /* thrust coefficient: thrust = kf * motor_cmd (N per unit cmd, cmd in [0,1]) */
    double kappa;        /* yaw drag torque coefficient: reaction torque = kappa * thrust */
    double motor_tau;    /* motor spin-up time constant (s), first-order lag */
    double motor_max_cmd;/* max commanded thrust per motor, Newtons */
    double g;            /* gravity, m/s^2 */
} drone_params_t;

typedef struct {
    vec3_t pos;          /* world frame position (ENU), meters */
    vec3_t vel;          /* world frame velocity, m/s */
    quat_t att;           /* body->world attitude quaternion */
    vec3_t omega_body;    /* body-frame angular rate, rad/s */
    double motor_thrust[4]; /* current actual thrust per motor, Newtons (lagged state) */
} drone_state_t;

void drone_params_default(drone_params_t *p);
void drone_state_init(drone_state_t *s);

/* Advance the simulation by dt seconds given commanded motor thrusts (Newtons, per motor,
 * already clipped to [0, motor_max_cmd] by the mixer). Uses RK4 integration. */
void drone_step(drone_state_t *s, const drone_params_t *p, const double motor_cmd[4], double dt);

#endif
