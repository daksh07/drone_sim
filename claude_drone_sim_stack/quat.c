#include <math.h>
#include "quat.h"

quat_t quat_identity(void) {
    // TODO: return the no-rotation quaternion
}

/* Hamilton product in scalar/vector form, with a = (w1, v1) and b = (w2, v2):
 *   scalar part = w1*w2 - dot(v1, v2)
 *   vector part = w1*v2 + w2*v1 + cross(v1, v2)
 * The cross term is why a*b != b*a. Expand it component by component. */
quat_t quat_mul(quat_t a, quat_t b) {
    // TODO: four lines, one per component
  
}

quat_t quat_conj(quat_t q) {
    // TODO: keep w, flip the sign of x, y, z
}

double quat_norm(quat_t q) {
    // TODO: sqrt of the sum of squares
}

/* Decide what happens when the norm is ~0. Returning identity is common,
 * but write down why you chose it. */
quat_t quat_normalize(quat_t q) {
    // TODO: guard the zero case, then divide each component by the norm
}
