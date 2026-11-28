#include "quat.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ============================================================
 * vec3 helpers - plain 3D vector arithmetic, nothing quaternion-
 * specific here. Used throughout the whole project for positions,
 * velocities, angular rates, torques, etc.
 * ============================================================ */

vec3_t vec3(double x, double y, double z) { vec3_t v = {x, y, z}; return v; }              /* pack 3 doubles into a vec3_t */
vec3_t vec3_add(vec3_t a, vec3_t b) { return vec3(a.x+b.x, a.y+b.y, a.z+b.z); }             /* a + b, componentwise */
vec3_t vec3_sub(vec3_t a, vec3_t b) { return vec3(a.x-b.x, a.y-b.y, a.z-b.z); }             /* a - b, componentwise */
vec3_t vec3_scale(vec3_t a, double s) { return vec3(a.x*s, a.y*s, a.z*s); }                 /* a * scalar s */

/* Cross product: a x b. Used in dynamics.c for the gyroscopic coupling
 * term (omega x I*omega) in the rigid-body rotation equation. */
vec3_t vec3_cross(vec3_t a, vec3_t b) {
    return vec3(a.y*b.z - a.z*b.y,   /* x component */
                a.z*b.x - a.x*b.z,   /* y component */
                a.x*b.y - a.y*b.x);  /* z component */
}

/* Dot product. Not currently called anywhere in this project, but a
 * standard utility to have alongside cross product. */
double vec3_dot(vec3_t a, vec3_t b) { return a.x*b.x + a.y*b.y + a.z*b.z; } /* sum of componentwise products */


/* ============================================================
 * quat_identity - the "no rotation" quaternion. w=1 means "zero
 * angle of rotation"; x,y,z=0 means "no axis component" since there's
 * nothing to rotate around. This is the starting attitude for both
 * the simulator (drone_state_init) and the estimator (estimator_init).
 * ============================================================ */
quat_t quat_identity(void) { quat_t q = {1,0,0,0}; return q; }  /* w=1, x=y=z=0 */

/* ============================================================
 * quat_normalize - rescale a quaternion back to unit length
 * (w^2+x^2+y^2+z^2 = 1), which is the mathematical requirement for it
 * to represent a valid rotation. Floating-point rounding error
 * accumulates over many small updates (e.g. every quat_integrate call
 * during a long simulation), so this gets called after every
 * operation that could drift off that constraint.
 * ============================================================ */
quat_t quat_normalize(quat_t q) {
    double n = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);  /* current length of q */
    /* Guard against dividing by (near) zero if something has gone
     * badly wrong upstream - fall back to identity rather than
     * producing NaN/Inf that would silently corrupt everything
     * downstream. */
    if (n < 1e-12) return quat_identity();                    /* degenerate case bailout */
    quat_t r = { q.w/n, q.x/n, q.y/n, q.z/n };                /* divide every component by length n */
    return r;
}

/* ============================================================
 * quat_mul - Hamilton quaternion product: a * b means "apply
 * rotation b, then apply rotation a" (composition, right-to-left,
 * same convention as matrix multiplication). This is the core
 * operation everything else in this file is built from.
 * ============================================================ */
quat_t quat_mul(quat_t a, quat_t b) {
    quat_t r;
    r.w = a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z;  /* scalar part of the product */
    r.x = a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y;  /* x component */
    r.y = a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x;  /* y component */
    r.z = a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w;  /* z component */
    return r;
}

/* ============================================================
 * quat_from_euler - build a quaternion from roll/pitch/yaw angles
 * (radians). Used any time a human-readable angle needs converting
 * into the quaternion representation the rest of the code uses
 * internally - e.g. main.c building q_desired from a setpoint in
 * degrees, or estimator.c's complementary filter blend.
 *
 * Standard aerospace convention: yaw, then pitch, then roll, each
 * built as a half-angle quaternion and combined - this specific
 * formula is the closed-form combination of that sequence, avoiding
 * having to do three separate quat_mul calls.
 * ============================================================ */
quat_t quat_from_euler(double roll, double pitch, double yaw) {
    /* Half-angle sines/cosines - quaternions encode HALF the rotation
     * angle in their trig components (a property of how the math
     * works out), so every angle gets divided by 2 here. */
    double cr = cos(roll*0.5),  sr = sin(roll*0.5);   /* roll half-angle cos/sin */
    double cp = cos(pitch*0.5), sp = sin(pitch*0.5);  /* pitch half-angle cos/sin */
    double cy = cos(yaw*0.5),   sy = sin(yaw*0.5);    /* yaw half-angle cos/sin */
    quat_t q;
    q.w = cr*cp*cy + sr*sp*sy;  /* scalar (rotation amount) part */
    q.x = sr*cp*cy - cr*sp*sy;  /* roll-dominant component */
    q.y = cr*sp*cy + sr*cp*sy;  /* pitch-dominant component */
    q.z = cr*cp*sy - sr*sp*cy;  /* yaw-dominant component */
    /* Normalize defensively - the trig combination should already
     * produce a unit quaternion, but normalizing costs nothing and
     * guards against floating-point rounding. */
    return quat_normalize(q);
}

/* ============================================================
 * quat_to_euler - the inverse of quat_from_euler: extract roll/pitch/
 * yaw (radians) back out of a quaternion. Used for logging (CSV
 * output in main.c) and inside estimator.c's Euler-angle blend
 * approach - anywhere a human needs to read an angle rather than the
 * raw quaternion.
 * ============================================================ */
void quat_to_euler(quat_t q, double *roll, double *pitch, double *yaw) {
    /* Roll: standard atan2-based extraction, no singularity here. */
    double sinr_cosp = 2*(q.w*q.x + q.y*q.z);       /* sin(roll)-proportional term */
    double cosr_cosp = 1 - 2*(q.x*q.x + q.y*q.y);   /* cos(roll)-proportional term */
    *roll = atan2(sinr_cosp, cosr_cosp);            /* recover roll angle */

    /* Pitch: this is the axis that hits gimbal lock at +-90 degrees.
     * asin's input must be clamped to [-1,1] - floating-point rounding
     * can push it slightly outside that range even when the true value
     * is exactly +-1, which would make asin() return NaN. The clamp
     * (via copysign) catches that and pins pitch to exactly +-90deg
     * instead of silently producing garbage. */
    double sinp = 2*(q.w*q.y - q.z*q.x);   /* sin(pitch)-proportional term */
    if (fabs(sinp) >= 1)
        *pitch = copysign(M_PI/2, sinp);   /* clamp to +-90deg at the gimbal-lock boundary */
    else
        *pitch = asin(sinp);               /* normal case: recover pitch angle */

    /* Yaw: same pattern as roll, no singularity. */
    double siny_cosp = 2*(q.w*q.z + q.x*q.y);      /* sin(yaw)-proportional term */
    double cosy_cosp = 1 - 2*(q.y*q.y + q.z*q.z);  /* cos(yaw)-proportional term */
    *yaw = atan2(siny_cosp, cosy_cosp);            /* recover yaw angle */
}

/* ============================================================
 * quat_rotate - rotate a vector v by quaternion q. Used throughout
 * the project any time a body-frame vector needs converting into
 * world frame - e.g. dynamics.c rotating body-z thrust into world
 * frame to compute acceleration, or sensors.c using the conjugate of
 * this to rotate world-frame gravity INTO body frame for the
 * simulated accelerometer reading.
 *
 * Standard formula for rotating a vector by a quaternion:
 * v' = q * v * q_conjugate (treating v as a quaternion with w=0).
 * ============================================================ */
vec3_t quat_rotate(quat_t q, vec3_t v) {
    quat_t vq = {0, v.x, v.y, v.z};             /* v as a "pure" quaternion (w=0) */
    quat_t qc = {q.w, -q.x, -q.y, -q.z};        /* conjugate of q = the reverse rotation */
    quat_t r = quat_mul(quat_mul(q, vq), qc);   /* sandwich product q*v*q_conjugate */
    return vec3(r.x, r.y, r.z);                 /* result's vector part is the rotated vector */
}

/* ============================================================
 * quat_integrate - advance an attitude forward in time given a body
 * angular rate (rad/s) over a small timestep dt. This is THE core
 * "attitude changes over time" operation in the whole project - used
 * by dynamics.c (the physics simulator advancing true attitude) and
 * estimator.c (the gyro-integration half of the complementary
 * filter).
 *
 * Implements the quaternion kinematic equation: qdot = 0.5 * q * omega,
 * then does a simple forward-Euler step (q_new = q + qdot*dt) followed
 * by renormalizing. This is an approximation (exact integration would
 * use the matrix exponential), but it's accurate enough at the small
 * timesteps (dt=0.001s) this project runs at.
 * ============================================================ */
quat_t quat_integrate(quat_t q, vec3_t omega_body, double dt) {
    /* omega as a pure quaternion (w=0), same trick as quat_rotate. */
    quat_t omega_q = {0, omega_body.x, omega_body.y, omega_body.z};  /* body rate packed as a quaternion */

    /* qdot = q * omega (quaternion kinematic equation - the 0.5
     * factor is applied below rather than here, same result either way). */
    quat_t qdot = quat_mul(q, omega_q);   /* rate of change of q */

    /* Forward-Euler step: q_new = q + 0.5*qdot*dt, component by component. */
    quat_t q_new;
    q_new.w = q.w + 0.5*qdot.w*dt;  /* advance scalar part */
    q_new.x = q.x + 0.5*qdot.x*dt;  /* advance x */
    q_new.y = q.y + 0.5*qdot.y*dt;  /* advance y */
    q_new.z = q.z + 0.5*qdot.z*dt;  /* advance z */

    /* This step drifts q_new slightly off unit length - renormalize
     * before returning so it remains a valid rotation. */
    return quat_normalize(q_new);
}

/* ============================================================
 * quat_error_vec - compute how far current attitude is from desired
 * attitude, expressed as a small body-frame rotation vector (radians,
 * small-angle approximation). This is the error signal the attitude
 * loop in controller.c feeds straight into its P gain.
 * ============================================================ */
vec3_t quat_error_vec(quat_t q_desired, quat_t q_current) {
    /* q_err = q_current^-1 * q_desired ; take vector part (scaled by 2) as
     * a small-angle body-frame rotation vector pointing from current -> desired. */

    /* Conjugate of q_current = the rotation that "undoes" current
     * attitude, i.e. q_current^-1 for a unit quaternion. */
    quat_t qc_inv = {q_current.w, -q_current.x, -q_current.y, -q_current.z};  /* inverse of current attitude */

    /* Composing q_current^-1 with q_desired gives "the rotation that
     * takes you from where you are to where you want to be." */
    quat_t q_err = quat_mul(qc_inv, q_desired);  /* current -> desired rotation */

    /* Quaternions have a sign ambiguity: q and -q represent the exact
     * same rotation. If w is negative, this particular representation
     * would correspond to "the long way around" - flipping every sign
     * picks the equivalent quaternion that represents the shortest
     * rotation instead, which is what a controller should always
     * correct toward. */
    if (q_err.w < 0) { /* take shortest path */
        q_err.w = -q_err.w; q_err.x = -q_err.x; q_err.y = -q_err.y; q_err.z = -q_err.z;  /* flip all signs */
    }

    /* For small angles, a quaternion's vector part (x,y,z) is
     * approximately half the rotation angle times the rotation axis -
     * so multiplying by 2 recovers something very close to "radians
     * of error around each body axis," which is exactly what a P
     * controller wants to multiply by a gain. */
    return vec3(2*q_err.x, 2*q_err.y, 2*q_err.z);  /* roll, pitch, yaw error, in radians */
}
