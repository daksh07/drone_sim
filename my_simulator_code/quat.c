#include "quat.h"
#include <math.h>

// Remember quat q = cos Q/2 + sin Q/2 (axis of rotation)
// if we rotate around z then it is (0i + 0j + 0k)
// any orientation in the world frame
// can be presented as a single rotation of angle Q around certain axis (xi + yj
// + zk) quat_identity just means no rotation in any axis, so world axis = body
// axis
quat_t quat_identity(void) {
  // TODO: return the no-rotation quaternion
  return (quat_t){1, 0, 0, 0};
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
  double mag_q = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;

  return sqrt(mag_q);
}

/* Decide what happens when the norm is ~0. Returning identity is common,
 * but write down why you chose it. */
quat_t quat_normalize(quat_t q) {
  // TODO: guard the zero case, then divide each component by the norm
  double mag_q = quat_norm(q);

  if (mag_q <= 0) {
    return (quat_t){1, 0, 0, 0};
  }

  double inv_mag = 1 / (mag_q);
  return (quat_t){q.w * inv_mag, q.x * inv_mag, q.y * inv_mag, q.z * inv_mag};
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
   * threshold is far below any real axis and far above double-precision noise.
   */
  if (len_vec <= 1e-12) {
    return (quat_t){1, 0, 0, 0};
  }

  double inv_mag = 1 / len_vec;
  double vec_mul = sin(angle / 2) * inv_mag;
  return (quat_t){q.w = cos(angle / 2), axis.x * vec_mul, axis.y * vec_mul,
                  axis.z * vec_mul};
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

  return (vec3_t){mul2.x, mul2.y, mul2.z};
}

/* Rotation matrix for a unit quaternion q = (w, x, y, z), body-to-world.
 * Derived by expanding q * (0, v) * conj(q) and collecting the coefficient of
 * each component of v. Column j is where body axis j ends up in the world
 * frame. Assumes q is unit length; a drifted q gives a matrix that scales
 * vectors. */
// So you can rotate a vector using qv'q in the function above, but
// when you have more than 3 vectors to rotate, converting q into dcm
// and then multiplying vector by dcm save computation cycles for more than 3
// vectors hence you neec quat_to_dcm, to use the dcm to rotate more than 3
// vectors
mat3_t quat_to_dcm(quat_t q) {
  double xx = q.x * q.x, yy = q.y * q.y,
         zz = q.z * q.z; // squares used on the diagonal
  double xy = q.x * q.y, xz = q.x * q.z,
         yz = q.y * q.z; // vector-vector products
  double wx = q.w * q.x, wy = q.w * q.y,
         wz = q.w * q.z; // scalar-vector products

  mat3_t R;
  R.m[0][0] = 1.0 - 2.0 * (yy + zz);
  R.m[0][1] = 2.0 * (xy - wz);
  R.m[0][2] = 2.0 * (xz + wy);
  R.m[1][0] = 2.0 * (xy + wz);
  R.m[1][1] = 1.0 - 2.0 * (xx + zz);
  R.m[1][2] = 2.0 * (yz - wx);
  R.m[2][0] = 2.0 * (xz - wy);
  R.m[2][1] = 2.0 * (yz + wx);
  R.m[2][2] = 1.0 - 2.0 * (xx + yy);
  // off-diagnol pairs differ only in the sign of the w term

  return R;
}

/* Roll, pitch and yaw use atan2 and asin of products of q's components.
 * Clamp the asin argument to [-1, 1]; rounding can push it just outside.
 * Note what happens near pitch = +/-90 deg: this is where Euler angles fail. */
euler_t quat_to_euler(quat_t q) {
  euler_t e;

  /* Normalise to guard against drift */
  double norm = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (norm > 0.0) {
    q.w /= norm;
    q.x /= norm;
    q.y /= norm;
    q.z /= norm;
  }

  /* Roll (x-axis rotation) */
  double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
  double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
  e.roll = atan2(sinr_cosp, cosr_cosp);

  /* Pitch (y-axis rotation), clamped for numerical safety */
  double sinp = 2.0 * (q.w * q.y - q.z * q.x);
  if (sinp >= 1.0) {
    e.pitch = M_PI / 2.0;
  } else if (sinp <= -1.0) {
    e.pitch = -M_PI / 2.0;
  } else {
    e.pitch = asin(sinp);
  }

  /* Yaw (z-axis roation) */
  double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  e.yaw = atan2(siny_cosp, cosy_cosp);

  return e;
}

/* Kinematics: q_dot = 0.5 * q * (0, omega_body).  Take one step of size dt,
 * then renormalize. Write down why renormalizing is needed. It is on the
 * plan's "done" list. */
quat_t quat_integrate(quat_t q, vec3_t omega_body, double dt) {
  double omega_norm =
      sqrt(omega_body.x * omega_body.x + omega_body.y * omega_body.y +
           omega_body.z * omega_body.z);
  double half_theta = 0.5 * omega_norm * dt;

  double c, k;
  if (half_theta > 1e-8) {
    c = cos(half_theta);
    k = sin(half_theta) / omega_norm;
  } else {
    /* Taylor series expansion avoid division by zero when stationary */
    c = 1.0 - 0.5 * half_theta * half_theta;
    k = 0.5 * dt * (1.0 - (half_theta * half_theta) / 6.0);
  }

  /* Delt quaternion: dq = [cos(|w|*dt/2), (w/|w|*sin(|w|*dt/2))] */
  double dw = c;
  double dx = omega_body.x * k;
  double dy = omega_body.y * k;
  double dz = omega_body.z * k;

  /* Hamilton product: q_new = q * dq (body-frame integration) */
  quat_t out;
  out.w = q.w * dw - q.x * dx - q.y * dy - q.z * dz;
  out.x = q.w * dx + q.x * dw + q.y * dz - q.z * dy;
  out.y = q.w * dy - q.x * dz + q.y * dw + q.z * dx;
  out.z = q.w * dz + q.x * dy - q.y * dx + q.z * dw;

  /* Renormalize to prevent floating-point drift */
  double sqrt_out = sqrt(out.w * out.w + out.x * out.x + out.y * out.y + out.z * out.z);
  out.w /= sqrt_out;
  out.x /= sqrt_out;
  out.y /= sqrt_out;
  out.z /= sqrt_out;

  return out;
}
