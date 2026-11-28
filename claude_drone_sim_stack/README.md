# Minimal C Quadrotor Flight Controller + Simulator

A from-scratch cascaded-PID flight controller flying a simulated rigid-body quadrotor.
No external dependencies beyond libc/libm - build with `make`.

## Build & run

```
make
./drone_sim
```

This writes `sim_log.csv` (position, attitude, rates, motor commands over time) and
prints a summary. Plot it with:

```
pip install pandas matplotlib
python3 plot/plot_log.py sim_log.csv
```

## Architecture

```
main.c            simulation loop: setpoint schedule, ties controller + physics together
controller.c/h     THE FLIGHT CONTROLLER
                     - attitude loop (P): angle error -> desired body rate
                     - rate loop (PID):   rate error  -> torque command   <- tune this first
                     - altitude loop (PD): altitude error -> total thrust
mixer.c/h          torque + thrust -> 4 individual motor thrust commands (matrix inversion)
dynamics.c/h       THE SIMULATOR: rigid-body 6DOF physics (RK4 on rotational dynamics,
                   quaternion attitude integration, motor spin-up lag, semi-implicit
                   Euler on translation). This stands in for "the real world."
quat.c/h           quaternion math (rotation, integration, error calculation)
```

### Why this order matters (rate loop -> attitude loop -> position loop)

The rate loop is the innermost and most safety-critical loop - it's what stops the
drone from flipping. It's tuned first, in isolation, before anything above it.
The attitude loop just tells the rate loop what rate to aim for. This sim currently
has no position-hold loop, which is why commanding roll/pitch causes the drone to
drift sideways - that's expected, and it's your next loop to build (see below).

### Important simplification (read this before you trust the numbers)

`main.c` feeds the controller **true simulator state** (`state.att`, `state.omega_body`)
directly, with zero sensor noise and zero estimation error. This is intentional: it lets
you validate your control-loop math and gains in a "perfect information" world first.
Every real flight controller instead reads noisy gyro/accel/mag and runs a state
estimator (complementary filter -> Madgwick/Mahony -> EKF) to *produce* that attitude
estimate. Adding that layer is Step 1 below, and it will very likely require re-tuning
your rate loop gains, since sensor noise and estimation lag change the dynamics of the
whole loop. Don't skip this step; it's most of what makes flight controller design hard
in practice.

## Sensor model + estimator (in progress - TODOs left for you)

`sensors.c/h` and `estimator.c/h` are scaffolded with working structure, helper
functions, and detailed comments, but the core math is left as numbered TODOs
(1 through 8, spanning both files plus a wiring step in `main.c`) for you to fill in:

- **TODOs 1-2** (`sensors.c`): add gyro noise + slowly-drifting bias
- **TODOs 3-4** (`sensors.c`): compute the true "which way is down" accelerometer
  reading (rotate gravity into body frame) + add noise
- **TODOs 5-7** (`estimator.c`): the complementary filter itself - gyro integration,
  accelerometer-derived tilt angle, and the blend between them
- **TODO 8** (`main.c`): once the estimator is tracking well, switch the controller
  from flying on true simulator state to flying on your estimate

The sim currently builds and runs correctly with these as inert placeholders - the
controller still flies on ground truth, unaffected. `sim_log.csv` already has
`est_roll_deg`/`est_pitch_deg`/`est_yaw_deg` columns and the plot script has a 5th
panel comparing true vs. estimated attitude, so as soon as you fill in the TODOs
you'll immediately see whether your filter is tracking or diverging - no extra
plumbing needed. Two build warnings about unused parameters are expected until
you fill these in; they'll disappear naturally.

Once that's done and `est.q_est` visibly tracks `state.att` well in the plot, wire
it into the controller per TODO 8 and expect to have to soften `rate_pid_roll`/
`rate_pid_pitch`'s D gain in `controller.c` - derivative terms amplify sensor noise,
and there's real noise in the loop for the first time now.

## Suggested next steps, after the estimator, in order

2. **Tune properly.** Right now the gains in `controller_init` are reasonable
   first guesses, not tuned. Try the classic manual tuning method: raise rate-loop P
   until you see sustained oscillation, back off ~30-50%, then add D to damp overshoot,
   then a small I to kill steady-state bias. Watch `sim_log_plot.png` after each change.

3. **Add a position-hold loop** (outermost, above attitude): position/velocity error
   in world frame -> desired roll/pitch angles (small-angle tilt to accelerate
   horizontally) + desired total thrust. This is what stops the sideways drift you
   see in the current roll/pitch test.

4. **Add wind/disturbance and motor asymmetry** to `dynamics.c` to stress-test
   robustness - real airframes are never perfectly symmetric.

5. **Once this is solid**, consider porting the same `controller.c` logic into
   Gazebo (as a plugin) or PX4 SITL (replacing its rate/attitude modules) for
   realistic aerodynamics, or onto real embedded hardware (STM32 + real IMU) -
   the control loop code itself barely needs to change, since it was written
   sensor-in/torque-out from the start.

## Tuning cheat sheet

| Symptom                          | Likely fix                                  |
|-----------------------------------|----------------------------------------------|
| Oscillates / never settles        | Reduce rate-loop P, or add/increase D        |
| Sluggish, slow to reach setpoint  | Increase rate-loop P, or attitude-loop P     |
| Settles off-target (steady bias)  | Increase rate-loop I slightly                |
| Twitchy/noisy motor output        | Reduce D (very sensitive to noise)           |
| Overshoots then oscillates back   | Reduce attitude-loop P (commanding rate too fast for rate loop to track) |
# drone_sim
