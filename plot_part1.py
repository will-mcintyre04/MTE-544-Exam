import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

FWD_CSV = "part1_data/eval_forward.csv"
LAT_CSV = "part1_data/eval_strafe_left.csv"
SPEED = 0.25 # m/s
DURATION = 4.0 # s

def get_trial(path):
    df = pd.read_csv(path, skipinitialspace=True)
    # get time from start
    t = (df["stamp"] - df["stamp"].iloc[0]).to_numpy()

    # get the ground truth and odometry data
    gx, gy = df["gt_x"].to_numpy(), df["gt_y"].to_numpy()
    ox, oy = df["odom_x"].to_numpy(), df["odom_y"].to_numpy()

    # Start slicing once ground-truth speed > 0.02 m/s
    # ie sqrt((gx1-gx0)^2 + (gy1-gy2)^2)
    speed = np.hypot(np.diff(gx), np.diff(gy)) / np.diff(t)

    # get the first timestamp where the speed is above the min (aka starts moving)
    t0 = t[np.argmax(speed > 0.02)]

    # get all timestamps after started moving and for the duration
    m = (t >= t0) & (t <= t0 + DURATION)

    # return positions at these times
    return gx[m], gy[m], ox[m], oy[m]

fwd = get_trial(FWD_CSV)
lat = get_trial(LAT_CSV)

fig, axes = plt.subplots(1, 2, figsize=(9, 4))
titles = [f"Ground Truth and Odometry Trajectory for Forward (v_x = {SPEED} m/s, T = {DURATION} s)",
          f"Ground Truth and Odometry Trajectory for Lateral (v_y = {SPEED} m/s, T = {DURATION} s)"]

# Shared axis span so both subplots use the exact same scale
# finds the largest x or y travel distance and adds 0.4m to it
span = max(np.ptp(np.concatenate([fwd[0], fwd[2], lat[0], lat[2]])),
           np.ptp(np.concatenate([fwd[1], fwd[3], lat[1], lat[3]]))) + 0.4

for ax, (gx, gy, ox, oy), title in zip(axes, [fwd, lat], titles):
    ax.plot(gx, gy, label="Ground truth")
    ax.plot(ox, oy, "--", label="Wheel odometry")

    # plot the start and end points at a higher z order
    ax.scatter(gx[0], gy[0], c="green", zorder=5, label="Start")
    ax.scatter(gx[-1], gy[-1], c="red", marker="X", zorder=5, label="End (GT)")
    ax.scatter(ox[-1], oy[-1], c="tab:orange", marker="x", zorder=5, label="End (Odom)")

    # get the center of the min and max values in x and y so we center our plot
    cx, cy = 0.5 * (gx.min() + gx.max()), 0.5 * (gy.min() + gy.max())
    ax.set_xlim(cx - span / 2, cx + span / 2)
    ax.set_ylim(cy - span / 2, cy + span / 2)
    ax.set_aspect("equal")
    ax.set_title(title)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.grid(True, linestyle=":")
    ax.legend(fontsize=8)

    err = np.hypot(gx - ox, gy - oy)
    print(f"{title} -> Mean err: {err.mean():.3f} m | Max/Final err: {err.max():.3f} m")

plt.tight_layout()
plt.savefig("figure1.png", dpi=300)
plt.show()