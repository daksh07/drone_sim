#include "controller.h"
#include "mixer.h"
#include <math.h>

/* ============================================================
 * pid_init - set up a fresh PID controller with given gains.
 * Called once per axis, at startup, from controller_init() below.
 * ============================================================ */
void pid_init(pid_t *pid, double kp, double ki, double kd, double integral_limit) {
    pid->kp = kp; pid->ki = ki; pid->kd = kd;   /* store the three gains */

    /* Running accumulated error (the I-term's memory) starts at zero -
     * no error has happened yet. */
    pid->integral = 0;

    /* Anti-windup clamp: how far the integral term is allowed to grow
     * before being capped. Prevents runaway accumulation if error
     * persists for a long time (e.g. while motors are saturated and
     * physically can't respond any faster). */
    pid->integral_limit = integral_limit;

    /* prev_error will hold last tick's error, for computing the
     * derivative term. has_prev=0 means "no real previous error yet" -
     * this guards against computing a fake derivative spike out of
     * nothing on the very first call. */
    pid->prev_error = 0;   /* no previous error to compare against yet */
    pid->has_prev = 0;     /* flag: not valid until first pid_update call */
}

/* ============================================================
 * pid_reset - clear a PID's accumulated memory (integral, derivative
 * history) without touching its gains. Not currently called anywhere
 * in this project, but useful if you ever want to reset controller
 * state after a mode switch without re-specifying kp/ki/kd.
 * ============================================================ */
void pid_reset(pid_t *pid) {
    pid->integral = 0;     /* clear accumulated I-term */
    pid->prev_error = 0;   /* clear D-term history */
    pid->has_prev = 0;     /* mark history invalid again */
}

/* ============================================================
 * pid_update - the actual PID math, run every control tick.
 * Takes the current error and timestep, returns this instant's
 * controller output (added torque, thrust correction, etc.
 * depending on what's calling it).
 * ============================================================ */
double pid_update(pid_t *pid, double error, double dt) {
    /* Integral term: accumulate error*dt each tick - this is the
     * discrete/numerical version of "area under the error curve over
     * time." Small errors sustained for a long time build up into a
     * meaningful correction; this is what eventually cancels
     * steady-state bias that pure P alone can't remove. */
    pid->integral += error * dt;   /* add this tick's contribution to the running total */

    /* Anti-windup: clip the integral back into [-limit, +limit] after
     * accumulating. Without this, persistent error (e.g. motors maxed
     * out and unable to respond) would let the integral term grow
     * unboundedly, causing a huge overshoot once the error finally
     * starts shrinking. */
    if (pid->integral >  pid->integral_limit) pid->integral =  pid->integral_limit;  /* cap high */
    if (pid->integral < -pid->integral_limit) pid->integral = -pid->integral_limit;  /* cap low */

    /* Derivative term: the discrete slope between this tick's error
     * and last tick's error, divided by the time between them -
     * Delta(error)/Delta(time), the standard finite-difference
     * approximation of a derivative. Guarded by has_prev (don't fake
     * a derivative on the very first call) and dt>0 (avoid a
     * divide-by-zero crash). NOTE: this term is genuinely noise-
     * sensitive - differentiating a noisy signal amplifies the noise,
     * which is why kd is kept very small (or zero) on axes reading
     * from real/noisy sensors. */
    double derivative = 0;
    if (pid->has_prev && dt > 0) derivative = (error - pid->prev_error) / dt;  /* rate of change of error */

    /* Bookkeeping for *next* call: remember this tick's error so the
     * next derivative calculation has something real to compare
     * against. */
    pid->prev_error = error;  /* save for next tick's derivative calc */
    pid->has_prev = 1;        /* history is now valid */

    /* Classic three-term sum: proportional (react to current error),
     * integral (react to accumulated past error), derivative (react
     * to how fast error is changing) - each scaled by its own gain,
     * summed into one output number. */
    return pid->kp * error + pid->ki * pid->integral + pid->kd * derivative;  /* P + I + D */
}

/* ============================================================
 * controller_init - set all gains and precomputed constants once,
 * at startup. Nothing here runs per-tick; it's configuration.
 * ============================================================ */
void controller_init(controller_t *c, const drone_params_t *p) {
    /* --- Rate loop: tune these first, on a real (or simulated) vehicle. ---
     * Start with only P, add D to damp overshoot, add tiny I to cancel steady bias.
     * roll/pitch: low D (0.0005) because real sensor noise is in this loop -
     * a higher D was found to amplify that noise directly into motor jitter. */
    pid_init(&c->rate_pid_roll,  0.10, 0.00, 0.0005, 0.5);  /* roll rate PID */
    pid_init(&c->rate_pid_pitch, 0.10, 0.00, 0.0005, 0.5);  /* pitch rate PID */
    /* yaw tuned separately from roll/pitch - it behaves differently
     * physically (driven by motor reaction torque, not direct tilt),
     * so it gets its own ki/integral_limit. */
    pid_init(&c->rate_pid_yaw,   0.10, 0.01, 0.000, 0.5);   /* yaw rate PID */

    /* --- Attitude loop: converts angle error directly to a desired rate. ---
     * This is pure P - all the dynamic tuning (I, D) happens one level
     * down in the rate loop above. */
    c->att_kp_rp  = 6.0;   /* rad/s of commanded rate per rad of angle error, roll/pitch */
    c->att_kp_yaw = 3.0;   /* same, but yaw gets its own (typically less aggressive) gain */
    c->max_rate   = 6.0;   /* clamp commanded rate, rad/s (~340 deg/s) - safety limit so a
                             * large angle error can never demand a physically absurd rate */

    /* --- Altitude hold: position -> climb-rate (clamped) -> thrust cascade. ---
     * Structurally identical to the attitude->rate cascade above, just one
     * level further out. The clamp (max_climb_rate) is the whole point: without
     * it, a big altitude error (e.g. commanding a climb from 0m to 10m) would
     * demand an enormous instantaneous thrust jump, saturating every motor and
     * stealing authority from roll/pitch attitude control at the same time. */
    c->alt_kp_pos = 1.5;      /* m/s of desired climb rate per meter of altitude error */
    c->max_climb_rate = 2.0;  /* m/s - never ask for a faster climb/descent than this */
    c->alt_kp_vel = 5.0;      /* N of thrust correction per m/s of climb-rate error */

    /* mass*g = exactly the thrust needed to counteract gravity and hover.
     * Precomputed once here so the altitude loop only has to compute a
     * *correction* on top of this baseline, rather than discovering the
     * whole hover thrust from scratch via feedback alone. */
    c->hover_thrust = p->mass * p->g;   /* baseline thrust for a stationary hover */


    c->pos_kp = 1.2;
    c->max_horizontal_speed = 4.0;
    c->vel_kp = 0.4;
    c->max_tilt_angle = 0.35;
}

/* ============================================================
 * controller_update - runs every control tick. This is the actual
 * cascade: attitude error -> desired rate -> torque, plus a separate
 * altitude error -> desired climb rate -> thrust branch, both meeting
 * at the mixer at the very end.
 * ============================================================ */
void controller_update(controller_t *c, const drone_params_t *p,
                        quat_t q_current, vec3_t omega_current, vec3_t pos_current, 
                        vec3_t pos_desired, vec3_t vel_current, double yaw_desired,
                        double dt, double motor_cmd_out[4]){
    

    /* ---- Outer most position loop: position error -> desired q ---- */
    double pos_err_x = pos_desired.x - pos_current.x;
    double pos_err_y = pos_desired.y - pos_current.y;

    double pos_sp_x = c->pos_kp * pos_err_x;                    //velocity setpoit for x
    double pos_sp_y = c->pos_kp * pos_err_y;                    //velocity setpoit for y
    
    if(pos_sp_x > c->max_horizontal_speed) pos_sp_x = c->max_horizontal_speed;
    if(pos_sp_x < -c->max_horizontal_speed) pos_sp_x = -c->max_horizontal_speed;
    if(pos_sp_y > c->max_horizontal_speed) pos_sp_y = c->max_horizontal_speed;
    if(pos_sp_y < -c->max_horizontal_speed) pos_sp_y = -c->max_horizontal_speed;

    double vel_err_x = pos_sp_x - vel_current.x;        
    double vel_err_y = pos_sp_y - vel_current.y;

    double accel_sp_x = c->vel_kp * vel_err_x;    // roll acceleration setpoint x according to error
    double accel_sp_y = c->vel_kp * vel_err_y;    // pitch acceleration setpoint y according to error
    
    double roll, pitch, yaw;
    quat_to_euler(q_current, &roll, &pitch, &yaw);
    double accel_forward = accel_sp_x * cos(yaw) + accel_sp_y * sin(yaw);
    double accel_left = -accel_sp_x * sin(yaw) + accel_sp_y * cos(yaw);

    double pitch_sp = atan(accel_forward / p->g);   // pitch setpoint according to forward acceleration
    double roll_sp = -atan(accel_left / p->g);      // roll setpoint according to left acceleration

    if(pitch_sp > c->max_tilt_angle) pitch_sp = c->max_tilt_angle;
    if(pitch_sp < -c->max_tilt_angle) pitch_sp = -c->max_tilt_angle;
    if(roll_sp > c->max_tilt_angle) roll_sp = c->max_tilt_angle;
    if(roll_sp < -c->max_tilt_angle) roll_sp = -c->max_tilt_angle;

    quat_t q_desired = quat_from_euler(roll_sp, pitch_sp, yaw_desired);   /* desired attitude quaternion */
    double alt_current = pos_current.z;   /* current altitude, m */
    double alt_desired = pos_desired.z;   /* desired altitude, m */
    double vel_z_current = vel_current.z;  /* current vertical velocity, m/s */

    /* ---- Outer attitude loop: angle error -> desired body rate ---- */

    /* quat_error_vec computes the small body-frame rotation vector
     * describing "how far off, and in what direction" the current
     * attitude is from the desired one - see quat.c for the math. */
    vec3_t att_err = quat_error_vec(q_desired, q_current); /* body-frame small-angle error, rad */

    /* Pure P: convert that angle error into a desired rate - "the
     * bigger the angle error, the faster I want to be correcting it
     * right now." */
    vec3_t rate_sp;
    rate_sp.x = c->att_kp_rp  * att_err.x;   /* desired roll rate */
    rate_sp.y = c->att_kp_rp  * att_err.y;   /* desired pitch rate */
    rate_sp.z = c->att_kp_yaw * att_err.z;   /* desired yaw rate */

    /* Safety clamp: apply max_rate per axis, both directions. Six
     * lines because C has no built-in vector clamp - each axis, each
     * sign, spelled out explicitly. */
    if (rate_sp.x >  c->max_rate) rate_sp.x =  c->max_rate;   /* clamp roll rate high */
    if (rate_sp.x < -c->max_rate) rate_sp.x = -c->max_rate;   /* clamp roll rate low */
    if (rate_sp.y >  c->max_rate) rate_sp.y =  c->max_rate;   /* clamp pitch rate high */
    if (rate_sp.y < -c->max_rate) rate_sp.y = -c->max_rate;   /* clamp pitch rate low */
    if (rate_sp.z >  c->max_rate) rate_sp.z =  c->max_rate;   /* clamp yaw rate high */
    if (rate_sp.z < -c->max_rate) rate_sp.z = -c->max_rate;   /* clamp yaw rate low */

    /* ---- Inner rate loop: rate error -> torque command (this is the loop that must run fast) ---- */

    /* Standard feedback error: desired rate minus actually-measured
     * rate. omega_current is imu.gyro since TODO 8 - i.e. the noisy
     * raw gyro reading, not a filtered value. This is why this loop
     * is sensitive to sensor noise. */
    double rate_err_x = rate_sp.x - omega_current.x;   /* roll rate error */
    double rate_err_y = rate_sp.y - omega_current.y;   /* pitch rate error */
    double rate_err_z = rate_sp.z - omega_current.z;   /* yaw rate error */

    /* Run each axis's rate error through its own full PID (the
     * function above) to get a torque command per axis. This is the
     * loop doing the actual stabilization work. */
    vec3_t torque_cmd;
    torque_cmd.x = pid_update(&c->rate_pid_roll,  rate_err_x, dt);   /* roll torque command */
    torque_cmd.y = pid_update(&c->rate_pid_pitch, rate_err_y, dt);   /* pitch torque command */
    torque_cmd.z = pid_update(&c->rate_pid_yaw,   rate_err_z, dt);   /* yaw torque command */

    /* ---- Altitude loop: position -> desired climb rate (clamped) -> velocity error -> thrust ---- */

    /* Standard position error: how far (in meters) are we from the
     * target altitude. */
    double alt_err = alt_desired - alt_current;   /* positive = need to climb */

    /* Position P: convert that altitude error into a desired climb
     * rate (m/s), NOT directly into thrust. This is the key
     * difference from a naive single-stage design. */
    double alt_sp = c->alt_kp_pos * alt_err;   /* desired climb rate, unclamped */

    /* Clamp the desired climb rate. This is what prevents a large
     * altitude error (e.g. 10 meters) from demanding an unrealistic,
     * saturating thrust jump - no matter how far away the target is,
     * the vehicle is never asked to want to climb/descend faster than
     * max_climb_rate. */
    if (alt_sp > c->max_climb_rate) alt_sp = c->max_climb_rate;    /* cap climb rate high */
    if (alt_sp < -c->max_climb_rate) alt_sp = -c->max_climb_rate;  /* cap descent rate low */

    /* Velocity error: desired (clamped) climb rate minus the actual
     * measured vertical velocity. This inner loop's job is now
     * "chase the desired climb rate," analogous to how the rate loop
     * chases the attitude loop's desired rate above. */
    double vel_error = alt_sp - vel_z_current;   /* how far off the current climb rate is */

    /* Convert velocity error into a thrust correction, added on top
     * of the precomputed hover_thrust baseline. Note this term also
     * naturally provides damping: as altitude approaches the target
     * and alt_sp shrinks toward zero, any residual real velocity
     * directly produces a correction opposing it - subsuming what
     * used to be a separate D term in the old single-stage design. */
    double thrust_total = c->hover_thrust + c->alt_kp_vel * vel_error;   /* baseline + correction */

    /* Physical safety clamp: thrust can never be negative (motors
     * can't pull, only push). */
    if (thrust_total < 0) thrust_total = 0;   /* floor at zero thrust */

    /* ---- Mixer: thrust + torque -> 4 motor commands ---- */

    /* Hand off the two things this whole cascade computed - one total
     * thrust number, one 3D torque vector - to the mixer, which solves
     * the 4 linear equations (see mixer.c) to produce the actual 4
     * individual motor commands, written into the caller's output array. */
    mixer_compute(thrust_total, torque_cmd, p, motor_cmd_out);
}
