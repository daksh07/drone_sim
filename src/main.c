#include <stdio.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#include "quat.h"
#include "dynamics.h"
#include "controller.h"
#include "sensors.h"
#include "estimator.h"

#define RAD (M_PI / 180.0) /* degrees -> radians conversion factor */

/* ============================================================
 * main - the simulation driver. Ties the physics simulator
 * (dynamics.c), sensor model (sensors.c), estimator (estimator.c),
 * and flight controller (controller.c) together into one runnable
 * loop.
 *
 * As of position-hold, the setpoint schedule below commands a target
 * POSITION (x, y, z in meters) plus a target yaw heading - it no
 * longer commands roll/pitch angles directly. Those are now computed
 * INSIDE controller_update by its own position-hold cascade (position
 * error -> clamped velocity -> world-frame accel -> yaw-rotated ->
 * tilt angle). main.c's job shrank to just "say where you want to
 * go," not "say how to tilt to get there."
 * ============================================================ */
int main(void) {
    /* ---- Set up the "real world" (physics simulator) ---- */
    drone_params_t params;
    drone_params_default(&params);   /* physical constants: mass, inertia, motor limits, etc. */

    drone_state_t state;
    drone_state_init(&state);        /* starting state: on the ground, level, motors off */

    /* ---- Set up the flight controller ---- */
    controller_t ctrl;
    controller_init(&ctrl, &params); /* all PID/cascade gains, precomputed hover thrust,
                                       * now including the position-hold gains too */

    /* ---- Set up the simulated sensors ---- */
    sensor_params_t sensor_params;
    sensor_params_default(&sensor_params); /* noise/bias characteristics for gyro+accel */

    /* ---- Set up the attitude estimator ---- */
    estimator_t est;
    estimator_init(&est, 0.98); /* alpha=0.98: complementary filter trusts gyro 98%, accel 2% per tick */

    /* ---- Timing ---- */
    const double dt = 0.001;      /* 1 kHz - matches typical real flight-controller rate-loop rates */
    const double duration = 20.0; /* simulate 15 seconds - longer than the old 10s baseline,
                                    * since the position-hold test schedule below needs extra
                                    * time to exercise x, then y, then a yaw change on top */
    const int log_every = 5;      /* only write every 5th physics step to CSV (200 Hz log rate) */

    /* ---- CSV log setup ----
     * roll_sp_deg/pitch_sp_deg are GONE from this header - there's no
     * such setpoint anymore, since position-hold computes tilt angles
     * internally rather than main.c picking them. x_sp/y_sp replace
     * them conceptually - the actual thing main.c now commands. */
    FILE *fp = fopen("sim_log.csv", "w");
    fprintf(fp, "t,x,y,z,roll_deg,pitch_deg,yaw_deg,wx,wy,wz,m0,m1,m2,m3,"
                "yaw_sp_deg,"
                "est_roll_deg,est_pitch_deg,est_yaw_deg,"
                "gyro_x,gyro_y,gyro_z,accel_x,accel_y,accel_z,"
                "x_sp,y_sp\n");  /* column headers */

    int n_steps = (int)(duration / dt); /* total number of 1ms physics steps to run: 15000 */

    /* ============================================================
     * MAIN SIMULATION LOOP - runs once per 1ms timestep, n_steps times total.
     * ============================================================ */
    for (int i = 0; i < n_steps; i++) {
        double t = i * dt; /* current simulated time, in seconds */

        /* ---- Setpoint schedule ----
         * A target POSITION (x, y, z), not angles. Default: hover in
         * place at 10m altitude. Overridden below to test the
         * position-hold cascade on each axis, one at a time and then
         * together. */
        vec3_t pos_desired = vec3(0, 0, 10.0);   /* default target: hover at origin, 10m up */
        double yaw_sp_deg = 0;                    /* yaw is still commanded directly - position-hold
                                                     * doesn't touch heading, only x/y/z */

        /* Fly 5m East (world +x), holding altitude, for a 4-second
         * window - exercises the horizontal position loop on x alone. */
        if (t >= 2.0 && t < 10.0)
            pos_desired = vec3(15.0, 0.0, 20.0);

        /* Then also move 5m North (world +y) while HOLDING x=5.0 -
         * tests both horizontal axes commanded together, not just
         * one at a time. */
        else if (t >= 10.0 && t < 15.0)
            pos_desired = vec3(5.0, 5.0, 10.0);

        /* Target reverts to the default (0,0,10) here since neither
         * if-branch above matches t>=10 - deliberate, so this window
         * tests "return to origin" at the same time as a yaw change. */

        /* Yaw command, added late and deliberately overlapping with
         * the position-hold return-to-origin above - the real test of
         * the yaw-frame rotation inside controller_update. If that
         * rotation has a sign or math error, the drone will visibly
         * fly the wrong direction the moment yaw starts changing,
         * even though pos_desired's own path is unchanged. */
        if (t >= 15.0)
            yaw_sp_deg = 90.0;

        /* ---- Sensors: take one simulated noisy IMU reading from the true state ---- */
        imu_sample_t imu = sensor_sample_imu(&state, &params, &sensor_params, dt);  /* noisy gyro+accel sample */

        /* ---- Estimator: fuse that noisy reading into an updated attitude estimate ---- */
        estimator_update(&est, imu, dt);   /* updates est.q_est in place */

        /* ---- Controller: estimate + noisy gyro + true position/velocity in, motor commands out ----
         * q_desired is no longer built here or passed in at all -
         * controller_update constructs it internally from the roll/
         * pitch its own position-hold loop computes, plus yaw_desired
         * below. state.pos and state.vel carry x, y, AND z together
         * (position-hold needs all three, not just altitude like
         * before). yaw_sp_deg is converted to radians right here, at
         * the call site - this is now the only place RAD gets applied
         * to the yaw setpoint. */
        double motor_cmd[4];
        controller_update(&ctrl, &params, est.q_est, imu.gyro,
                           state.pos, pos_desired, state.vel,
                           yaw_sp_deg * RAD,
                           dt, motor_cmd);

        /* ---- Physics: advance the "real world" by one timestep given those motor commands ---- */
        drone_step(&state, &params, motor_cmd, dt);   /* updates state in place */

        /* ---- Logging (only every log_every-th step, see log_every above) ---- */
        if (i % log_every == 0) {
            /* Extract true attitude as Euler angles, purely for
             * human-readable CSV output - the controller itself never
             * uses Euler angles internally, only quaternions. */
            double roll, pitch, yaw;
            quat_to_euler(state.att, &roll, &pitch, &yaw);   /* true attitude, radians */

            /* Same extraction for the estimator's fused attitude, so
             * true vs. estimated can be compared directly in the plot. */
            double est_roll, est_pitch, est_yaw;
            quat_to_euler(est.q_est, &est_roll, &est_pitch, &est_yaw);   /* estimated attitude, radians */

            /* Write one CSV row. Note pos_desired.x/y appear at the
             * end as x_sp/y_sp - these are the ACTUAL commanded
             * target this tick, letting the plot compare true
             * position against target directly, the same way roll_sp
             * used to let you compare true vs. target angle before
             * position-hold existed. */
            fprintf(fp, "%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.2f,%.3f,%.3f,%.3f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.3f,%.3f\n",
                    t, state.pos.x, state.pos.y, state.pos.z,           /* time, true position */
                    roll/RAD, pitch/RAD, yaw/RAD,                       /* true attitude, degrees */
                    state.omega_body.x, state.omega_body.y, state.omega_body.z,  /* true body rates */
                    motor_cmd[0], motor_cmd[1], motor_cmd[2], motor_cmd[3],       /* motor commands */
                    yaw_sp_deg,                                          /* the one setpoint still
                                                                            * commanded directly */
                    est_roll/RAD, est_pitch/RAD, est_yaw/RAD,            /* estimated attitude, degrees */
                    imu.gyro.x, imu.gyro.y, imu.gyro.z,                  /* raw noisy gyro */
                    imu.accel.x, imu.accel.y, imu.accel.z,               /* raw noisy accel */
                    pos_desired.x, pos_desired.y);                       /* target x/y - what
                                                                            * position-hold is
                                                                            * actually chasing */
        }
    }

    fclose(fp);
    printf("Simulation complete: %d steps over %.1fs, logged to sim_log.csv\n", n_steps, duration);
    /* Now reports full 3D final position (x,y,z), not just altitude -
     * position-hold means x and y are worth checking too, not just
     * whether the drone reached the right height. */
    printf("Final position: (%.3f, %.3f, %.3f)\n", state.pos.x, state.pos.y, state.pos.z);
    return 0;
}