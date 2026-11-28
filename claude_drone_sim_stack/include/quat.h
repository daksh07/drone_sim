#ifndef QUAT_H
#define QUAT_H

/*
 * Minimal quaternion library for attitude representation.
 * Convention: q = [w, x, y, z], body-to-world rotation (Hamilton, right-handed).
 * World frame: ENU (x=East, y=North, z=Up). Body frame: x=forward, y=left, z=up.
 */

typedef struct {
    double w, x, y, z;
} quat_t;

typedef struct {
    double x, y, z;
} vec3_t;

vec3_t vec3(double x, double y, double z);
vec3_t vec3_add(vec3_t a, vec3_t b);
vec3_t vec3_sub(vec3_t a, vec3_t b);
vec3_t vec3_scale(vec3_t a, double s);
vec3_t vec3_cross(vec3_t a, vec3_t b);
double vec3_dot(vec3_t a, vec3_t b);

quat_t quat_identity(void);
quat_t quat_normalize(quat_t q);
quat_t quat_mul(quat_t a, quat_t b);
quat_t quat_from_euler(double roll, double pitch, double yaw); /* radians */
void   quat_to_euler(quat_t q, double *roll, double *pitch, double *yaw);

/* Rotate a body-frame vector into world frame using q (body->world). */
vec3_t quat_rotate(quat_t q, vec3_t v);

/* Integrate attitude given body angular rate omega (rad/s) over dt (seconds). */
quat_t quat_integrate(quat_t q, vec3_t omega_body, double dt);

/* Shortest-path quaternion error between desired and current attitude,
 * expressed as a body-frame rotation vector (small-angle approx for control). */
vec3_t quat_error_vec(quat_t q_desired, quat_t q_current);

#endif
