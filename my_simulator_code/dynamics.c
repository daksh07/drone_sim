#include "dynamics.h"

/* Small vec3 helpers. Put these in quat.h or a vec3.h, your choice.
 * You need them everywhere from here on. */
vec3_t vec3_add(vec3_t a, vec3_t b) { /* TODO */ }
vec3_t vec3_scale(vec3_t a, double k) { /* TODO */ }
vec3_t vec3_cross(vec3_t a, vec3_t b) { /* TODO */ }

/* The four equations of motion:
 *   dpos   = vel
 *   dvel   = gravity + (thrust force rotated into world) / mass
 *   dq     = 0.5 * q (x) (0, omega)
 *   domega = I^-1 * (torque - omega x (I * omega))
 * Hints:
 *  - gravity in NED is +g on z, thrust is along -z_body. What is the world
 *    vector for "thrust, level"? Use quat_rotate_vec on the body thrust vector.
 *  - the quaternion derivative is the same product your quat_integrate used
 *    internally, but here you want the raw derivative, not a step.
 *  - I is diagonal, so I*omega is three multiplies and I^-1 is three divides.
 *  - the omega x (I omega) term is the gyroscopic term. Leave it in.  */
deriv_t dynamics_deriv(state_t s, params_t p, input_t u) {
  deriv_t d;
  // TODO: dpos
  // TODO: dvel
  // TODO: dq
  // TODO: domega
  return d;
}

/* s + h*d, field by field. Quaternion: add h*dq componentwise, do NOT
 * normalise here. Think about why (RK4 stage states are only used to
 * evaluate derivatives, they are never the answer). */
state_t state_advance(state_t s, deriv_t d, double h) {
  // TODO
}

/* (k1 + 2*k2 + 2*k3 + k4) / 6, field by field. */
deriv_t deriv_blend(deriv_t k1, deriv_t k2, deriv_t k3, deriv_t k4) {
  // TODO
}

/* RK4 with a constant input over the step:
 *   k1 = f(s)
 *   k2 = f(s + dt/2 * k1)
 *   k3 = f(s + dt/2 * k2)
 *   k4 = f(s + dt   * k3)
 *   s_new = s + dt * blend(k1..k4), then normalise q ONCE at the end.
 * Write down why holding the input constant across the step is a
 * simplification, and when it stops being a good one. */
state_t dynamics_step(state_t s, params_t p, input_t u, double dt) {
  // TODO
}
