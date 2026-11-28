#!/usr/bin/env python3
"""
Plot sim_log.csv produced by ./drone_sim.
Usage: python3 plot_log.py [path/to/sim_log.csv]
Requires: pip install matplotlib pandas
"""
import sys
import pandas as pd
import matplotlib.pyplot as plt

path = sys.argv[1] if len(sys.argv) > 1 else "sim_log.csv"
df = pd.read_csv(path)

# 7 panels: attitude, rates, altitude, motors, estimator tracking,
# NEW position-hold tracking, and raw sensor noise. sharex=True links
# all x-axes together so zooming/panning on one moves them all.
fig, axes = plt.subplots(7, 1, figsize=(10, 21), sharex=True)

# Panel 0: true attitude over time. roll/pitch no longer have their
# own setpoint columns to overlay - since position-hold, they're an
# OUTPUT of the controller, not something directly commanded, so
# there's nothing equivalent to "roll_sp" to compare against anymore.
# yaw still has a real external setpoint, so its dashed reference line
# stays.
axes[0].plot(df.t, df.roll_deg, label="roll")
axes[0].plot(df.t, df.pitch_deg, label="pitch")
axes[0].plot(df.t, df.yaw_deg, label="yaw")
axes[0].plot(df.t, df.yaw_sp_deg, "--", label="yaw sp")
axes[0].set_ylabel("angle (deg)")
axes[0].legend(loc="upper right", fontsize=8)
axes[0].set_title("Attitude (roll/pitch are now position-hold outputs, not direct setpoints)")

# Panel 1: raw body angular rates (the rate loop's own working
# variables) - unaffected by position-hold, same as always.
axes[1].plot(df.t, df.wx, label="wx (roll rate)")
axes[1].plot(df.t, df.wy, label="wy (pitch rate)")
axes[1].plot(df.t, df.wz, label="wz (yaw rate)")
axes[1].set_ylabel("rate (rad/s)")
axes[1].legend(loc="upper right", fontsize=8)
axes[1].set_title("Body angular rates")

# Panel 2: altitude over time - the z-axis of position-hold, using
# the same climb-rate-limited cascade built before position-hold
# existed. Unchanged by this feature, included for context.
axes[2].plot(df.t, df.z, label="altitude (z)")
axes[2].set_ylabel("meters")
axes[2].legend(loc="upper right", fontsize=8)
axes[2].set_title("Altitude hold")

# Panel 3: the 4 individual motor thrust commands - the final output
# of the whole cascade, after the mixer. Good place to spot
# saturation (commands pinned at 0 or motor_max_cmd) or noise-driven
# jitter.
axes[3].plot(df.t, df.m0, label="m0 front")
axes[3].plot(df.t, df.m1, label="m1 right")
axes[3].plot(df.t, df.m2, label="m2 back")
axes[3].plot(df.t, df.m3, label="m3 left")
axes[3].set_ylabel("thrust (N)")
axes[3].legend(loc="upper right", fontsize=8)
axes[3].set_title("Motor commands")

# Panel 4: complementary filter accuracy - true vs. estimated
# roll/pitch. Still meaningful after position-hold: the estimator's
# job (fusing noisy gyro+accel into a clean attitude estimate) hasn't
# changed at all, only what USES that estimate has (the position loop
# now sits upstream of it).
axes[4].plot(df.t, df.roll_deg, label="true roll", alpha=0.6)
axes[4].plot(df.t, df.est_roll_deg, "--", label="estimated roll")
axes[4].plot(df.t, df.pitch_deg, label="true pitch", alpha=0.6)
axes[4].plot(df.t, df.est_pitch_deg, "--", label="estimated pitch")
axes[4].set_ylabel("angle (deg)")
axes[4].legend(loc="upper right", fontsize=8)
axes[4].set_title("Estimator tracking: true vs. estimated attitude (fill in the TODOs to make this converge)")

# Panel 5: NEW - the actual payoff of position-hold. Plots true x/y
# against their commanded targets (x_sp/y_sp, logged straight from
# pos_desired each tick) - the direct horizontal analog of what
# panel 2 already shows for altitude. This is the panel to watch for
# tuning position-hold gains, or for spotting sign errors: if true
# x/y moves AWAY from target instead of toward it, something in the
# position/velocity/tilt-angle chain has the wrong sign.
axes[5].plot(df.t, df.x, label="true x")
axes[5].plot(df.t, df.x_sp, "--", label="x target")
axes[5].plot(df.t, df.y, label="true y")
axes[5].plot(df.t, df.y_sp, "--", label="y target")
axes[5].set_ylabel("meters")
axes[5].legend(loc="upper right", fontsize=8)
axes[5].set_title("Position-hold tracking: true vs. target x/y")

# Panel 6: raw sensor noise visualization - true rate vs. the actual
# noisy gyro_x reading sensors.c outputs. Unaffected by position-hold;
# kept last since it's the most "under the hood" diagnostic panel.
axes[6].plot(df.t, df.wx, label="true wx (no noise)", linewidth=1.5)
axes[6].plot(df.t, df.gyro_x, label="raw gyro_x (noisy)", linewidth=0.5, alpha=0.7)
axes[6].set_ylabel("rate (rad/s)")
axes[6].set_xlabel("time (s)")
axes[6].legend(loc="upper right", fontsize=8)
axes[6].set_title("Raw sensor noise: true rate vs. what sensors.c actually outputs")

plt.tight_layout()
out = path.replace(".csv", "_plot.png")
plt.savefig(out, dpi=120)
print(f"Saved plot to {out}")
plt.show()