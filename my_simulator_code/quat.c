#include <math.h>
#include "quat.h"

quat_t quat_identity(void) {
    // TODO: return the no-rotation quaternion
  return (quat_t){1,0,0,0};
}

/* Hamilton product in scalar/vector form, with a = (w1, v1) and b = (w2, v2):
 *   scalar part = w1*w2 - dot(v1, v2)
 *   vector part = w1*v2 + w2*v1 + cross(v1, v2)
 * The cross term is why a*b != b*a. Expand it component by component. */
quat_t quat_mul(quat_t a, quat_t b) {
    // TODO: four lines, one per component
  quat_t r;
  r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
  r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
  r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
  r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;

  return r;
}

quat_t quat_conj(quat_t q) {
    // TODO: keep w, flip the sign of x, y, z
  q.x = q.x * -1;
  q.y = q.y * -1;
  q.z = q.z * -1;

  return q;
}

double quat_norm(quat_t q) {
    // TODO: sqrt of the sum of squares
  double  mag_q = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;

  return sqrt(mag_q);
}

/* Decide what happens when the norm is ~0. Returning identity is common,
 * but write down why you chose it. */
quat_t quat_normalize(quat_t q) {
    // TODO: guard the zero case, then divide each component by the norm
  double mag_q = quat_norm(q);

  if (mag_q <= 0){
    return (quat_t){1,0,0,0};
  }
  
  double inv_mag = 1/(mag_q);
  return (quat_t){
    q.w * inv_mag,
    q.x * inv_mag,
    q.y * inv_mag,
    q.z * inv_mag
  };
}

/* From the concept: w = cos(angle/2), vector part = unit axis * sin(angle/2).
 * Normalize the axis first. Decide what a zero axis returns, as before. */
quat_t quat_from_axis_angle(vec3_t axis, double angle) {
  quat_t q;
  double len_vec = sqrt(axis.x * axis.x + axis.y * axis.y + axis.z * axis.z);
 
/* From the concept: w = cos(angle/2), vector part = unit axis * sin(angle/2).
 * The axis is normalized first, since the formula needs a unit direction.
 * A zero (or near-zero) axis has no direction, so there is no rotation to
 * describe. Return identity ("do nothing") instead of dividing by ~0, which
 * would give NaN or an arbitrary rotation from rounding noise. The 1e-12
 * threshold is far below any real axis and far above double-precision noise. */
  if (len_vec <= 1e-12){
    return (quat_t){1,0,0,0};
  }

  double inv_mag = 1/len_vec;
  double vec_mul = sin(angle/2) * inv_mag; 
  return (quat_t){
    q.w = cos(angle/2),
    axis.x * vec_mul,
    axis.y * vec_mul,
    axis.z * vec_mul
  };
}


/* Rotation is the sandwich q * (0, v) * conj(q). Build the pure quaternion
 * (0, v), use your quat_mul twice, and read off x, y, z.
 * Later you can try the cheaper cross-product form and compare. */
vec3_t quat_rotate_vec(quat_t q, vec3_t v) {
  quat_t r;
  r.w = 0;
  r.x = v.x;
  r.y = v.y;
  r.z = v.z;

  quat_t mul1 = quat_mul(q, r);
  quat_t mul2 = quat_mul(mul1, quat_conj(q));

  return (vec3_t){
    mul2.x,
    mul2.y,
    mul2.z
  };
}

/* Rotation matrix for a unit quaternion q = (w, x, y, z), body-to-world.
 * Derived by expanding q * (0, v) * conj(q) and collecting the coefficient of each
 * component of v. Column j is where body axis j ends up in the world frame.
 * Assumes q is unit length; a drifted q gives a matrix that scales vectors. */
mat3_t quat_to_dcm(quat_t q) {
  double xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;  // squares used on the diagonal
  double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;  // vector-vector products
  double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;  // scalar-vector products

  mat3_t R;
  R.m[0][0] = 1.0 - 2.0 * (yy + zz); R.m[0][1] = 2.0 * (xy -wz);         R.m[0][2] = 2.0 * (xz + wy);
  R.m[1][0] = 2.0 * (xy + wz);       R.m[1][1] = 1.0 - 2.0 * (xx + zz);  R.m[1][2] = 2.0 * (yz - wx);
  R.m[2][0] = 2.0 * (xz -wy);        R.m[2][1] = 2.0 * (yz + wx);        R.m[2][2] = 1.0 - 2.0 * (xx + yy);
                                      // off-diagnol pairs differ only in the sign of the w term 

  return R;
}


/* Roll, pitch and yaw use atan2 and asin of products of q's components.
 * Clamp the asin argument to [-1, 1]; rounding can push it just outside.
 * Note what happens near pitch = +/-90 deg: this is where Euler angles fail. */
euler_t quat_to_euler(quat_t q) {
    // TODO
}

/* Kinematics: q_dot = 0.5 * q * (0, omega_body).  Take one step of size dt,
 * then renormalize. Write down why renormalizing is needed. It is on the
 * plan's "done" list. */
quat_t quat_integrate(quat_t q, vec3_t omega_body, double dt) {
    // TODO
}
