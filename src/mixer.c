#include "mixer.h"

/* ============================================================
 * mixer_compute - THE motor mixer. Converts what the controller
 * wants (one total thrust number, one 3D torque vector) into what
 * the 4 physical motors actually need to be commanded to.
 *
 * This is the mathematical INVERSE of dynamics.c's
 * compute_thrust_torque() - that function goes motor-thrusts ->
 * thrust+torque (the physics of what motors produce); this one goes
 * thrust+torque -> motor-thrusts (solving backward for what motor
 * commands would produce a desired thrust+torque).
 *
 * Derivation: compute_thrust_torque defines
 *   T  = f0+f1+f2+f3
 *   Tx = a*(f1-f3)
 *   Ty = a*(f2-f0)
 *   Tz = k*(f0-f1+f2-f3)
 * Four linear equations, four unknowns (f0..f3) - solving that system
 * algebraically gives exactly the four lines below. You can verify by
 * substituting them back into the equations above and confirming they
 * reproduce T, Tx, Ty, Tz.
 * ============================================================ */
void mixer_compute(double thrust_total, vec3_t torque, const drone_params_t *p,
                    double motor_cmd_out[4]) {
    double a = p->arm_len;   /* arm length, meters - lever-arm for roll/pitch torque */
    double k = p->kappa;     /* yaw drag-torque coefficient */
    double T = thrust_total; /* desired total thrust, Newtons */
    double Tx = torque.x, Ty = torque.y, Tz = torque.z;  /* desired roll/pitch/yaw torque */

    /* Each motor command is: 1/4 of total thrust (shared baseline)
     * plus/minus its share of each torque axis it's responsible for.
     * Notice each motor only appears in ONE of the two tilt-torque
     * terms (Tx or Ty, never both) - e.g. motor 0 (front) only reacts
     * to pitch torque, not roll torque at all. Every motor appears in
     * the yaw term (Tz), since yaw comes from ALL 4 motors' reaction
     * torque, not a front/back or left/right split. */
    motor_cmd_out[0] = T/4.0 - Ty/(2*a) + Tz/(4*k); /* front: pitch + yaw contributions */
    motor_cmd_out[1] = T/4.0 + Tx/(2*a) - Tz/(4*k); /* right: roll + yaw contributions */
    motor_cmd_out[2] = T/4.0 + Ty/(2*a) + Tz/(4*k); /* back:  pitch + yaw contributions */
    motor_cmd_out[3] = T/4.0 - Tx/(2*a) - Tz/(4*k); /* left:  roll + yaw contributions */

    /* Physical clamp: no motor can produce negative thrust (it can
     * only push, not pull) or more than its rated maximum. If the
     * requested thrust+torque combination is genuinely infeasible
     * (e.g. asking for more total authority than 4 motors at max
     * thrust can provide), this silently clips rather than failing -
     * which is exactly the actuator-saturation behavior that caused
     * the roll-tracking problem during the unclamped 10m climb test. */
    for (int i = 0; i < 4; i++) {
        if (motor_cmd_out[i] < 0) motor_cmd_out[i] = 0;                        /* floor at 0N */
        if (motor_cmd_out[i] > p->motor_max_cmd) motor_cmd_out[i] = p->motor_max_cmd; /* ceiling at rated max */
    }
}
