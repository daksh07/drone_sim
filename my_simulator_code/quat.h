#ifndef QUAT_H
#define QUAT_H

/* Conventions (never mix these):
 *  - Hamilton quaternion, storage order w, x, y, z
 *  - q rotates body-frame vectors into the world frame (body-to-world)
 *  - Frame (NED / ENU): TODO decide before weekend 2
 */

typedef struct { double w, x, y, z; } quat_t;   // plain struct, passed by value

quat_t quat_identity(void);                     // w=1, rest 0
quat_t quat_mul(quat_t a, quat_t b);            // Hamilton product a*b (order matters)
quat_t quat_conj(quat_t q);                     // negate the vector part
double quat_norm(quat_t q);                     // sqrt(w^2+x^2+y^2+z^2)
quat_t quat_normalize(quat_t q);                // divide by norm; guard against zero

#endif
