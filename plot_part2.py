import numpy as np
import matplotlib.pyplot as plt

import rclpy
from mapUtilities import mapManipulator
from utilities import FileReader

# Paths for all runs
A_ODOM = "part2_data/eval_a_rawSensor.csv"
A_PF = "part2_data/eval_a_Particle.csv"
B_ODOM = "part2_data/eval_b_rawSensor.csv"
B_PF = "part2_data/eval_b_Particle.csv"
B_N50 = "part2_data/eval_b_Particle_n50.csv"
B_AROT = "part2_data/eval_b_Particle_laser_sig_05.csv"

# goal a and goal b
GOAL_A = (0.014, 3.443)
GOAL_B = (4.300, -3.278)


def load(filename):
    headers, rows = FileReader(filename).read_file()
    data = np.array(rows)
    return {h: data[:, i] for i, h in enumerate(headers)}

# Table 2 values: position error of the estimate the robot navigated on (loc = odom for odometry only)
def print_stats(name, d):
    e_loc = np.hypot(d["loc_x"] - d["gt_x"], d["loc_y"] - d["gt_y"])

    print(f"----{name} ")
    print(f"  loc  pos error: mean {e_loc.mean():.3f} m, max {e_loc.max():.3f} m, final {e_loc[-1]:.3f} m")


# Load arena obstacle points (just like plot_eval.py)
rclpy.init()
m_utilities = mapManipulator("arena.yaml")
allObstacles = np.array(m_utilities.getAllObstacles())
rclpy.try_shutdown()


# Figure 2: Goal A & Goal B Trajectories (Odometry-only vs. Default PF)
fig2, axes = plt.subplots(1, 2, figsize=(13, 6.5))

for ax, odom_file, pf_file, goal, title in [
    (axes[0], A_ODOM, A_PF, GOAL_A, "(a) Goal A"),
    (axes[1], B_ODOM, B_PF, GOAL_B, "(b) Goal B"),
]:
    odom = load(odom_file)
    pf = load(pf_file)

    print_stats(f"{title} - Odometry Only", odom)
    print_stats(f"{title} - Default PF", pf)

    # plot the obstacles
    ax.plot(allObstacles[:, 0], allObstacles[:, 1], ".", color="0.4", ms=2)

    # Ground truths and estimates
    ax.plot(odom["gt_x"], odom["gt_y"], "r-", lw=1.5, label="odom run: ground truth")
    ax.plot(odom["loc_x"], odom["loc_y"], color="orange", linestyle="--", lw=1.5, label="odom run: estimate")
    ax.plot(pf["gt_x"], pf["gt_y"], "b-", lw=1.5, label="PF run: ground truth")
    ax.plot(pf["loc_x"], pf["loc_y"], "c--", lw=1.5, label="PF run: particle filter")

    # Start and goal markers
    ax.plot(pf["gt_x"][0], pf["gt_y"][0], "go", ms=7, label="start")
    ax.plot(*goal, "*", color="gold", markeredgecolor="black", ms=14, label="goal")

    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title(title)
    ax.grid(True, linestyle=":", alpha=0.5)

fig2.legend(*axes[0].get_legend_handles_labels(), loc="lower center", ncol=3)
fig2.tight_layout(rect=(0, 0.11, 1, 0.98))
fig2.savefig("figure2.png", dpi=200)


# Figure 3: Goal B Parameter Sensitivity (Position Error over Time)
fig3, ax1 = plt.subplots(figsize=(9, 4))

for path, style, label in [
    (B_PF, "C0-", "Default PF (N = 500, laser_sig= 0.10)"),
    (B_N50, "C1-", "PF with N = 50"),
    (B_AROT, "C2-", "PF with laser_sig=0.5"),
]:
    d = load(path)
    if path != B_PF:
        print_stats(label, d)

    t = d["stamp"] - d["stamp"][0]
    gx, gy = d["gt_x"], d["gt_y"]

    e_pos = np.hypot(d["loc_x"] - gx, d["loc_y"] - gy)

    # Align t = 0 to the moment the robot begins moving
    speed = np.hypot(np.diff(gx), np.diff(gy)) / np.diff(t)
    i0 = np.argmax(speed > 0.02)
    t_aligned = t[i0:] - t[i0]

    ax1.plot(t_aligned, e_pos[i0:], style, lw=1.4, label=label)

ax1.set_ylabel("position error [m]")
ax1.set_xlabel("time since motion start [s]")
ax1.set_title("Goal B: Particle Filter Parameter Comparison")
ax1.grid(True)
ax1.legend(loc="upper right")

fig3.tight_layout()
fig3.savefig("figure3.png", dpi=200)

plt.show()