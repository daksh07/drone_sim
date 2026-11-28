#include "estimator.h"
#include <math.h>

/* ============================================================
 * estimator_init - start the fused attitude estimate at "level, no
 * rotation" (matches drone_state_init's starting attitude), and store
 * the blend factor alpha that controls how much the filter trusts
 * gyro vs accelerometer each update.
 * ============================================================ */
void estimator_init(estimator_t *est, double alpha) {
    est->q_est = quat_identity();   /* start level, no rotation */
    est->alpha = alpha;             /* e.g. 0.98 = trust gyro 98%, accelerometer 2% per tick */
}

/* ============================================================
 * estimator_update - THE complementary filter. Called once per
 * control tick with one fresh noisy IMU sample; updates est->q_est
 * to be a new, better attitude estimate that blends a fast-but-
 * drifting gyro-only estimate with a slow-but-stable accelerometer-
 * only estimate.
 * ============================================================ */
void estimator_update(estimator_t *est, imu_sample_t sample, double dt) {

    /* ---- STEP 1: gyro (fast) estimate ----
     * Integrate the noisy gyro sample forward from the CURRENT fused
     * estimate (not from scratch) - this is the "trust the gyro
     * short-term" half of the filter. Uses the same quat_integrate
     * function the physics simulator itself uses to advance true
     * attitude - conceptually this is "what would our attitude be if
     * we only had this gyro reading to go on." */
    quat_t q_gyro = quat_integrate(est->q_est, sample.gyro, dt);   /* gyro-only attitude estimate */

    /* ---- STEP 2: accelerometer (slow) estimate ----
     * Turn the accelerometer's body-frame "which way is down" reading
     * into an independent roll/pitch estimate via geometry (see the
     * earlier discussion of atan2-based tilt sensing). Yaw is left at
     * 0 here deliberately - gravity looks identical no matter which
     * way the drone is facing, so the accelerometer fundamentally
     * cannot supply any yaw information. */
    double roll_acc  = atan2(sample.accel.y, sample.accel.z);   /* tilt angle from gravity, roll axis */
    double pitch_acc = atan2(-sample.accel.x, sqrt(sample.accel.y*sample.accel.y + sample.accel.z*sample.accel.z));  /* pitch axis */
    quat_t q_accel = quat_from_euler(roll_acc, pitch_acc, 0.0);   /* accel-only attitude estimate, yaw=0 */

    /* ---- STEP 3: blend ----
     * Quaternions can't just be weighted-averaged component-wise (the
     * result wouldn't be a valid unit-length rotation), so both
     * candidate quaternions get converted to Euler angles first, the
     * scalar complementary-filter blend formula is applied per-axis,
     * then the result is converted back into a quaternion. This is
     * the "easier, Euler-angle blend" approach (option (a) from the
     * original design comments) - small geometric error at large
     * angles, but simple and effective. */
    double gyro_roll, gyro_pitch, gyro_yaw;
    quat_to_euler(q_gyro, &gyro_roll, &gyro_pitch, &gyro_yaw);    /* unpack gyro estimate to angles */

    double accel_roll, accel_pitch, accel_yaw;
    quat_to_euler(q_accel, &accel_roll, &accel_pitch, &accel_yaw); /* unpack accel estimate to angles (accel_yaw unused, always 0) */

    /* The actual complementary-filter formula: fused = alpha*fast + (1-alpha)*slow,
     * applied separately to roll and pitch. */
    double fused_roll = est->alpha * gyro_roll + (1 - est->alpha) * accel_roll;    /* blended roll */
    double fused_pitch = est->alpha * gyro_pitch + (1 - est->alpha) * accel_pitch; /* blended pitch */

    /* Yaw comes from the gyro estimate ONLY - there is no accel_yaw
     * term to blend in, for the reason noted in Step 2 above. This
     * means yaw has no drift correction in this filter at all (unlike
     * roll/pitch, which get continuously nudged back toward the
     * accelerometer's gravity-based reading) - a real limitation this
     * simple filter has, which a magnetometer would normally fix. */
    double fused_yaw = gyro_yaw;    /* no accelerometer correction available for yaw */

    /* Build the final fused quaternion from the blended angles. Note
     * the argument order matters here - quat_from_euler expects
     * (roll, pitch, yaw), matching its declared parameter order. */
    est->q_est = quat_from_euler(fused_roll, fused_pitch, fused_yaw);   /* new fused attitude estimate */
}
