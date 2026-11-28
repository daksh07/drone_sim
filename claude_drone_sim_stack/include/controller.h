#ifndef CONTROLLER_H
#define CONTROLLER_H

#include "quat.h"
#include "dynamics.h"

typedef struct {
    double kp, ki, kd;
    double integral;
    double integral_limit;
    double prev_error;
    int    has_prev;
} pid_t;

void   pid_init(pid_t *pid, double kp, double ki, double kd, double integral_limit);
double pid_update(pid_t *pid, double error, double dt);
void   pid_reset(pid_t *pid);

typedef struct {
    double att_kp_rp;
    double att_kp_yaw;
    double max_rate;

    pid_t rate_pid_roll;
    pid_t rate_pid_pitch;
    pid_t rate_pid_yaw;

    double alt_kp_pos;
    double max_climb_rate;
    double alt_kp_vel;
    double hover_thrust;

    double pos_kp;                      //position error (m) → desired horizontal velocity (m/s)
    double max_horizontal_speed;        //clamp on that velocity, same spirit as max_climb_rate
    double vel_kp;                      //velocity error (m/s) → desired horizontal acceleration (m/s²)
    double max_tilt_angle;              /* safety clamp on the resulting roll/pitch setpoint (radians) — 
                                        *  this is the new one with no altitude-loop equivalent, 
                                        *  and it matters: nothing else stops a big position error 
                                        *  from demanding a 90° lean otherwise. */
} controller_t;

void controller_init(controller_t *c, const drone_params_t *p);

void controller_update(controller_t *c, const drone_params_t *p,
                        quat_t q_current, vec3_t omega_current, vec3_t pos_current,
                        vec3_t pos_desired, vec3_t vel_current, double yaw_desired,
                        double dt, double motor_cmd_out[4]);

#endif
