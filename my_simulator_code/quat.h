#ifndef QUAT_H
#define QUAT_H
#define PI 3.141593
/* Conventions (never mix these):
 *  - Hamilton quaternion, storage order w, x, y, z
 *  - World frame NED: x north, y east, z down (gravity is +z)
 *  - Body frame FRD: x forward, y right, z down
 *  - q rotates body-to-world: v_world = q * v_body * conj(q)
 *  - Euler angles are aerospace ZYX in radians: yaw about z (positive clockwise
 *    from above), pitch about y (positive nose up), roll about x (positive right wing down)
 */
typedef struct { double w, x, y, z; } quat_t;   // plain struct, passed by value
typedef struct { double x, y, z; } vec3_t;
typedef struct { double m[3][3]; } mat3_t;       // row-major, v_world = R * v_body
typedef struct { double roll, pitch, yaw; } euler_t;

quat_t  quat_from_axis_angle(vec3_t axis, double angle);          // axis need not be unit
vec3_t  quat_rotate_vec(quat_t q, vec3_t v);                      // body -> world
mat3_t  quat_to_dcm(quat_t q);
euler_t quat_to_euler(quat_t q);
quat_t  quat_integrate(quat_t q, vec3_t omega_body, double dt);   // body rates in rad/s

quat_t quat_identity(void);                     // w=1, rest 0
quat_t quat_mul(quat_t a, quat_t b);            // Hamilton product a*b (order matters)
quat_t quat_conj(quat_t q);                     // negate the vector part
double quat_norm(quat_t q);                     // sqrt(w^2+x^2+y^2+z^2)
quat_t quat_normalize(quat_t q);                // divide by norm; guard against zero

#endif
