#include "sensors.h"
#include <math.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ============================================================
 * sensor_params_default - initial noise/bias characteristics for the
 * simulated IMU. These numbers are meant to be roughly representative
 * of a real low-cost MEMS IMU (the kind found on small hobby/racing
 * flight controllers), not any specific real chip's datasheet.
 * ============================================================ */
void sensor_params_default(sensor_params_t *sp) {
    sp->gyro_noise_std     = 0.01;   /* rad/s, ~0.6 deg/s - fast, zero-mean jitter on every gyro reading */
    sp->gyro_bias_walk_std = 0.02;   /* rad/s per sqrt(second) - see the random-walk scaling
                                       * comment in sensor_sample_imu below for why sqrt(dt)
                                       * matters here */
    sp->gyro_bias          = vec3(0, 0, 0); /* bias starts at zero and wanders over time */
    sp->accel_noise_std    = 0.05;   /* m/s^2 - fast, zero-mean jitter on every accel reading */
}

/* ============================================================
 * gaussian_noise - Box-Muller transform: turns two uniform random
 * numbers into one normally-distributed (bell-curve) random number.
 * Real sensor noise is well-approximated by a Gaussian distribution,
 * which is why this shape is used rather than plain uniform rand().
 * Called once per axis, per sample, throughout sensor_sample_imu below.
 * ============================================================ */
double gaussian_noise(double std_dev) {
    /* rand() returns an integer in [0, RAND_MAX]. The +1.0/+2.0 offsets
     * keep both u1 and u2 strictly inside the open interval (0,1) -
     * log(0) would be -infinity and break the formula below if u1
     * were ever allowed to be exactly 0. */
    double u1 = ((double) rand() + 1.0) / ((double) RAND_MAX + 2.0);   /* uniform random in (0,1) */
    double u2 = ((double) rand() + 1.0) / ((double) RAND_MAX + 2.0);   /* second, independent uniform random */
    /* The actual Box-Muller formula: combines the two uniform samples
     * into one standard-normal (mean 0, std-dev 1) sample, then scales
     * by the requested std_dev. */
    double z = sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);   /* standard normal sample */
    return z * std_dev;   /* scale to the requested standard deviation */
}

/* ============================================================
 * sensor_sample_imu - simulate one IMU reading (gyro + accelerometer)
 * from the true simulator state. This is what stands in for a real
 * sensor driver - main.c calls this every control tick instead of
 * ever looking at state->omega_body or state->att directly, so the
 * rest of the pipeline (estimator, controller) only ever sees
 * realistically noisy, imperfect data - exactly like real firmware.
 * ============================================================ */
imu_sample_t sensor_sample_imu(const drone_state_t *state, const drone_params_t *params,
                                sensor_params_t *sp, double dt) {
    imu_sample_t sample;

    /* ---- GYROSCOPE ---- */

    /* Bias random walk: each tick, nudge the accumulated bias by a
     * small random amount. This models real gyro bias slowly drifting
     * over time (due to temperature changes, etc.) rather than being
     * a fixed constant offset. Scaling the step's std-dev by sqrt(dt)
     * is the standard way to make a random walk's drift RATE
     * independent of how often you sample it - run this at 1kHz or
     * 100Hz and the bias wanders at the same real-world rate either way. */
    sp->gyro_bias.x += gaussian_noise(sp->gyro_bias_walk_std * sqrt(dt));   /* nudge x bias */
    sp->gyro_bias.y += gaussian_noise(sp->gyro_bias_walk_std * sqrt(dt));   /* nudge y bias */
    sp->gyro_bias.z += gaussian_noise(sp->gyro_bias_walk_std * sqrt(dt));   /* nudge z bias */

    /* The noisy reading: true rate, plus the slowly-wandering bias,
     * plus fast zero-mean measurement noise - three separate error
     * sources stacked on top of the ground truth, matching how real
     * gyro error is usually modeled. */
    sample.gyro.x = state->omega_body.x + sp->gyro_bias.x + gaussian_noise(sp->gyro_noise_std);  /* true + bias + noise */
    sample.gyro.y = state->omega_body.y + sp->gyro_bias.y + gaussian_noise(sp->gyro_noise_std);  /* true + bias + noise */
    sample.gyro.z = state->omega_body.z + sp->gyro_bias.z + gaussian_noise(sp->gyro_noise_std);  /* true + bias + noise */

    /* ---- ACCELEROMETER ---- */

    /* Near-hover approximation: assume the accelerometer mostly senses
     * gravity's reaction force, rotated into the body frame (ignoring
     * the vehicle's own thrust-induced linear acceleration - see the
     * "specific force" discussion for the full picture). In world
     * frame, that reaction force points straight up with magnitude g:
     * vec3(0, 0, params->g).
     *
     * quat_rotate(q, v) rotates a vector from BODY frame into WORLD
     * frame. We need the opposite direction here - taking the known
     * WORLD-frame gravity vector and finding what it looks like from
     * the (possibly tilted) sensor's own body-frame point of view.
     * The conjugate of a quaternion (negate x,y,z, keep w) represents
     * the reverse rotation, so rotating by the conjugate runs the
     * transformation backward. */
    quat_t q_conj = { state->att.w, -state->att.x, -state->att.y, -state->att.z };  /* reverse rotation */
    vec3_t true_accel_body = quat_rotate(q_conj, vec3(0, 0, params->g));            /* gravity, in body frame */

    /* Add fast zero-mean noise per axis - accelerometers don't
     * typically have a slow-drifting bias term the way gyros do (or
     * at least it's much less significant), so there's no bias
     * random-walk step here, unlike the gyro above. */
    sample.accel.x = true_accel_body.x + gaussian_noise(sp->accel_noise_std);   /* true + noise */
    sample.accel.y = true_accel_body.y + gaussian_noise(sp->accel_noise_std);   /* true + noise */
    sample.accel.z = true_accel_body.z + gaussian_noise(sp->accel_noise_std);   /* true + noise */

    (void) dt; /* dt is already used above (bias random-walk scaling); this silences
                * an unused-parameter warning in case a future edit removes that usage */
    return sample;
}
