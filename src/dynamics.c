#include "dynamics.h"
#include <math.h>
#include <string.h>

/*
 * Motor layout ("+" configuration, viewed from above, body x=forward, y=left):
 *
 *              front (motor 0)
 *                   |
 *   left (motor 3) --+-- right (motor 1)
 *                   |
 *              back (motor 2)
 *
 * Motors 0,2 spin CCW; motors 1,3 spin CW (opposite pairs cancel yaw reaction at hover).
 */

/* ============================================================
 * drone_params_default - fills in the physical constants for a small
 * simulated quadrotor. These are what get tuned if you're modeling a
 * different real airframe - e.g. once your Pi Zero hardware arrives,
 * you'd measure its actual mass/inertia and replace these.
 * ============================================================ */
void drone_params_default(drone_params_t *p) {
    p->mass        = 1.2;      /* kg, small quad */
    p->Ixx         = 0.02;     /* kg*m^2, roll-axis moment of inertia */
    p->Iyy         = 0.02;     /* kg*m^2, pitch-axis - same as roll, assuming a symmetric frame */
    p->Izz         = 0.04;     /* kg*m^2, yaw-axis - typically larger, mass is spread further from this axis */
    p->arm_len     = 0.20;     /* meters, center of frame to each motor */
    p->kf          = 1.0;      /* thrust already in Newtons via mixer, so kf unused here (kept for future motor-speed model) */
    p->kappa       = 0.02;     /* yaw reaction torque produced per Newton of motor thrust
                                 * (propeller drag torque - spinning the prop against air
                                 * resistance pushes back on the frame around the yaw axis) */
    p->motor_tau   = 0.02;     /* 20ms motor spin-up lag - real motors don't reach commanded
                                 * thrust instantly, this models that first-order delay */
    p->motor_max_cmd = 4.0;    /* Newtons max thrust per motor (4x6=24N >> 1.2kg*9.81 hover thrust, plenty of authority) */
    p->g           = 9.81;     /* m/s^2, standard gravity */
}

/* ============================================================
 * drone_state_init - zero out a fresh simulator state: sitting still,
 * on the ground, level, motors off. This is the starting condition
 * main.c's simulation loop begins from every run.
 * ============================================================ */
void drone_state_init(drone_state_t *s) {
    s->pos = vec3(0, 0, 0);           /* world-frame position, origin */
    s->vel = vec3(0, 0, 0);           /* not moving */
    s->att = quat_identity();         /* level, no rotation */
    s->omega_body = vec3(0, 0, 0);    /* not spinning */
    for (int i = 0; i < 4; i++) s->motor_thrust[i] = 0.0; /* motors off */
}

/* ============================================================
 * compute_thrust_torque - convert the 4 individual (lagged, actual)
 * motor thrusts into one total thrust and one 3D body-frame torque.
 * This is the FORWARD direction of the mixer math - mixer.c's
 * mixer_compute() is the inverse of exactly this function, solving
 * for motor thrusts given a desired thrust+torque instead.
 * ============================================================ */
static void compute_thrust_torque(const drone_state_t *s, const drone_params_t *p,
                                   double *thrust_total, vec3_t *torque) {
    const double *f = s->motor_thrust;  /* f[0..3] = front, right, back, left thrust, Newtons */

    /* Total thrust is just the sum - all 4 motors push along the same
     * body +z axis, so their magnitudes add directly. */
    *thrust_total = f[0] + f[1] + f[2] + f[3];

    /* Roll torque: difference between right (motor 1) and left (motor
     * 3) thrust, scaled by the arm length (longer arm = more torque
     * per Newton of thrust difference, same lever-arm principle as a
     * seesaw). */
    torque->x = p->arm_len * (f[1] - f[3]);              /* roll:  right - left  */

    /* Pitch torque: same idea, back (motor 2) minus front (motor 0). */
    torque->y = p->arm_len * (f[2] - f[0]);               /* pitch: back - front  */

    /* Yaw torque: NOT from differential thrust - from differential
     * propeller drag. Motors 0,2 spin one direction, 1,3 spin the
     * other (see the ASCII diagram above); at matched thrust their
     * reaction torques cancel. Any imbalance between the two motor
     * pairs produces a net yaw torque, hence the alternating +/- signs. */
    torque->z = p->kappa   * (f[0] - f[1] + f[2] - f[3]); /* yaw reaction torque  */
}

/* ============================================================
 * omega_dot_fn - Euler's rigid-body rotation equation: given the
 * current spin rate and an applied torque, compute angular
 * acceleration. This is the physics "derivative function" that
 * drone_step's RK4 integrator below calls 4 times per timestep.
 * ============================================================ */
static vec3_t omega_dot_fn(vec3_t omega, vec3_t torque, const drone_params_t *p) {
    vec3_t wd;
    /* Standard form: I*omega_dot = torque - omega x (I*omega).
     * The second term is the "gyroscopic coupling" - a spinning body
     * with different inertia on different axes doesn't respond to
     * torque in a perfectly straightforward way; rotation on one axis
     * couples into the others. This is a real physical effect, not a
     * simulation artifact - it's why real flight controllers care
     * about it too. With diagonal inertia (no cross-terms, as here),
     * it works out to this per-axis form. */
    wd.x = (torque.x - (p->Izz - p->Iyy) * omega.y * omega.z) / p->Ixx;  /* roll angular accel */
    wd.y = (torque.y - (p->Ixx - p->Izz) * omega.z * omega.x) / p->Iyy;  /* pitch angular accel */
    wd.z = (torque.z - (p->Iyy - p->Ixx) * omega.x * omega.y) / p->Izz;  /* yaw angular accel */
    return wd;
}

/* ============================================================
 * drone_step - THE simulator. Advances the entire vehicle state by
 * one timestep dt, given commanded motor thrusts. This is the
 * function main.c calls every loop iteration to move the "real world"
 * forward - the controller never sees or touches this directly, it
 * only sends motor_cmd in and (via sensors.c) reads sensor data
 * derived from the resulting state back out.
 * ============================================================ */
void drone_step(drone_state_t *s, const drone_params_t *p, const double motor_cmd[4], double dt) {

    /* ---- 1. Motor spin-up lag ----
     * Real motors ramp up to commanded thrust over time (motor_tau),
     * not instantly. exp(-dt/tau) is the exact analytical solution to
     * the first-order lag differential equation, so this update is
     * numerically exact and stable no matter how big or small dt is -
     * no approximation error here, unlike the RK4/Euler steps below. */
    double decay = exp(-dt / p->motor_tau);   /* fraction of "old thrust" remaining after this step */
    for (int i = 0; i < 4; i++) {
        double cmd = motor_cmd[i];   /* raw commanded thrust for this motor */
        /* Clip the commanded thrust to what's physically achievable
         * before applying the lag - a motor can't be commanded to
         * produce negative thrust or more than its rated max. */
        if (cmd < 0) cmd = 0;                          /* can't produce negative thrust */
        if (cmd > p->motor_max_cmd) cmd = p->motor_max_cmd;  /* can't exceed rated max */
        /* Exponential approach from current actual thrust toward the
         * (clipped) commanded thrust. */
        s->motor_thrust[i] = cmd + (s->motor_thrust[i] - cmd) * decay;  /* blend toward cmd */
    }

    /* ---- 2. Thrust + torque from the (just-updated) motor state ---- */
    double thrust_total;
    vec3_t torque;
    compute_thrust_torque(s, p, &thrust_total, &torque);

    /* ---- 3. Rotational dynamics: RK4 integration of angular rate ----
     * Classic 4th-order Runge-Kutta: sample the derivative function
     * (omega_dot_fn) at 4 points across the timestep and combine them
     * with the standard RK4 weights (1,2,2,1)/6. Far more accurate
     * than a single Euler step for the same dt. Torque is treated as
     * constant across the 4 sub-samples within one timestep, which is
     * an excellent approximation given how small dt (1ms) is here. */
    vec3_t w = s->omega_body;                                              /* current body rate */
    vec3_t k1 = omega_dot_fn(w, torque, p);                                /* slope at start of step */
    vec3_t k2 = omega_dot_fn(vec3_add(w, vec3_scale(k1, dt/2)), torque, p); /* slope at midpoint, using k1 */
    vec3_t k3 = omega_dot_fn(vec3_add(w, vec3_scale(k2, dt/2)), torque, p); /* slope at midpoint, using k2 */
    vec3_t k4 = omega_dot_fn(vec3_add(w, vec3_scale(k3, dt)), torque, p);  /* slope at end of step, using k3 */
    vec3_t domega = vec3_scale(
        vec3_add(vec3_add(k1, vec3_scale(k2, 2)), vec3_add(vec3_scale(k3, 2), k4)),
        dt / 6.0);                             /* weighted average of the 4 slopes: (k1+2k2+2k3+k4)/6 */
    s->omega_body = vec3_add(w, domega);       /* apply the change over this timestep */

    /* ---- 4. Attitude: integrate the quaternion using the NEW body rate ----
     * Uses quat_integrate from quat.c - an exponential-map-style
     * integrator that's numerically stable and always keeps the
     * quaternion at unit length (no separate renormalization needed
     * here, quat_integrate already does it internally). */
    s->att = quat_integrate(s->att, s->omega_body, dt);

    /* ---- 5. Translational dynamics: thrust + gravity -> position/velocity ----
     * Thrust always acts along the body's own +z axis; quat_rotate
     * converts that into world-frame direction using the attitude we
     * just updated above (so a tilted drone's thrust correctly points
     * partly sideways in world frame - this is exactly what makes
     * tilting cause horizontal acceleration/drift). */
    vec3_t thrust_body = vec3(0, 0, thrust_total);           /* thrust vector in body frame (always +z) */
    vec3_t thrust_world = quat_rotate(s->att, thrust_body);  /* same vector, rotated into world frame */
    vec3_t accel = vec3_scale(thrust_world, 1.0 / p->mass);  /* F=ma -> a=F/m */
    accel.z -= p->g;  /* gravity always pulls straight down in world frame */

    /* Semi-implicit Euler: update velocity first, then use the NEW
     * velocity to update position. Simpler than RK4, but accurate
     * enough at millisecond-scale dt for translational motion, which
     * changes much more slowly than rotation does. */
    s->vel = vec3_add(s->vel, vec3_scale(accel, dt));  /* v = v + a*dt */
    s->pos = vec3_add(s->pos, vec3_scale(s->vel, dt)); /* x = x + v*dt, using the NEW v */

    /* ---- Ground constraint ----
     * Purely a simulation-safety convenience: without this, an early
     * tuning mistake (e.g. controller commanding negative thrust or
     * flipping the drone) would let position.z go negative and keep
     * falling forever through an imaginary floor. This clamps it at
     * ground level and zeroes downward velocity on contact, roughly
     * approximating "landed" rather than modeling real ground contact
     * physics (no bounce, no friction). */
    if (s->pos.z < 0) {
        s->pos.z = 0;                        /* snap back to ground level */
        if (s->vel.z < 0) s->vel.z = 0;       /* stop downward motion on contact */
    }
}
