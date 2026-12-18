"""Make the README figures: the scoreboard chart and the replay animation.

    python docs/make_figures.py so101_new_calib.xml    # both
    python docs/make_figures.py                        # the scoreboard only

`so101_new_calib.xml` is the official SO-101 MuJoCo model (TheRobotStudio/SO-ARM100).
The chart numbers are copied from docs/RESULTS_REAL.md and docs/RESULTS_SIM.md, where
each has the script that measures it: step moves from hardware/second_day_summary.py,
hand-moved leader from hardware/natural_motion.sh, 250 g from hardware/results/so101_loads.md,
BAM's rig from benchmark/bam_logs.py and benchmark/bam_compare.jl. The animation replays
teleoperation run 2 of the real arm, which is in no fit, with the official values and with the calibrated ones.
Needs mujoco, numpy, matplotlib and pillow.
"""
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).parent.parent / "hardware"))
from replay_mujoco import NAMES, load_model, replay  # noqa: E402

ZERO = np.array([2048, 2048, 2048, 2048, 2048, 1426])
POSE = np.array([2047, 1400, 2500, 2047, 2047, 2047])
INK, MUTED, OURS, OTHER, BASE = "#1f2328", "#6e7781", "#0969da", "#bf8700", "#d0d7de"


def scoreboard(path):
    tests = ["Step moves\n40 logs, next day", "Hand-moved leader\n5 runs", "250 g in the gripper, 3 logs\nfitted with payload logs"]
    bars = {  # mrad RMS, all joints, in MuJoCo, on logs in no fit
        "Official model": ([50.8, 40.5, 35.7], BASE),
        "mujoco.sysid": ([12.9, 8.0, np.nan], "#f2cc60"),
        "mujoco.sysid, own delay": ([9.1, 7.3, 11.4], "#d4a72c"),
        "mujoco.sysid + our delays": ([9.1, 7.2, 10.5], OTHER),
        "ActuatorID.jl": ([8.3, 6.2, 8.6], OURS),
    }
    fig, (ax, bam) = plt.subplots(1, 2, figsize=(10.5, 3.8), gridspec_kw={"width_ratios": [3, 1.25]})
    width = 0.16
    for k, (label, (values, color)) in enumerate(bars.items()):
        x = np.arange(len(tests)) + (k - (len(bars) - 1) / 2) * width
        ax.bar(x, values, width, color=color, label=label)
        for xi, v in zip(x, values):
            ax.text(xi, (0 if np.isnan(v) else v) + 1, "not run" if np.isnan(v) else f"{v:.1f}",
                    ha="center", fontsize=7, color=INK if not np.isnan(v) else MUTED, rotation=0 if not np.isnan(v) else 90)
    ax.set_xticks(np.arange(len(tests)), tests, fontsize=9)
    ax.set_ylabel("error vs real arm, mrad RMS", fontsize=9)
    ax.set_title("Real SO-101 replayed in MuJoCo, logs in no fit (lower is better)", fontsize=10, loc="left", color=INK)
    ax.legend(frameon=False, fontsize=8, loc="upper right")

    tools = ["BAM m1\n3000 trials", "BAM m1\n1000 trials", "ActuatorID.jl"]
    error = [0.50, 2.6, 0.49]   # sin_sin, the harder validation log; fit time on one core
    seconds = [58, 20, 4.5]
    bam.bar(tools, error, color=[OTHER, OTHER, OURS], width=0.6)
    bam.axhline(0.44, color=MUTED, lw=1, ls="--")
    bam.text(1.0, 0.36, "encoder floor", ha="center", va="top", fontsize=7.5, color=MUTED)
    for i, (e, s) in enumerate(zip(error, seconds)):
        bam.text(i, e + 0.05, f"{e:.2f}\n{s:g} s", ha="center", fontsize=7.5, color=INK)
    bam.set_ylim(0, 3.1)
    bam.set_title("BAM's rig, simulated", fontsize=10, loc="left", color=INK)
    bam.tick_params(axis="x", labelsize=8)
    for a in (ax, bam):
        a.spines[["top", "right"]].set_visible(False)
        a.tick_params(colors=INK)
    fig.tight_layout()
    fig.savefig(path, dpi=160)


def animation(xml, path, log_path="hardware/logs_teleop/so101_teleop2.csv", seconds=8.0, fps=15):
    log = np.genfromtxt(log_path, delimiter=",", names=True)
    offset = (POSE - ZERO) * 2 * np.pi / 4096
    t = log["t"]
    commands = np.column_stack([log[f"command_{n}"] for n in NAMES]) + offset
    angles = np.column_stack([log[f"angle_{n}"] for n in NAMES]) + offset
    official = replay(*load_model(xml), t, commands, angles[0])
    model, delay = load_model(xml, "hardware/results/so101_calibrated_mixed.toml")
    calibrated = replay(model, delay, t, commands, angles[0])

    from matplotlib.animation import FuncAnimation, PillowWriter
    # the joint and 8 s in which the official model is furthest off, to show what it gets wrong
    joint, start = max(((j, s) for j in range(5) for s in np.arange(0, t[-1] - seconds, 0.5)),
                       key=lambda js: np.std(official[(t >= js[1]) & (t <= js[1] + seconds), js[0]] - angles[(t >= js[1]) & (t <= js[1] + seconds), js[0]]))
    window = (t >= start) & (t <= start + seconds)
    x = t[window] - start
    lines = [("Real arm", angles, INK, 2.2), ("Official model", official, OTHER, 1.6), ("ActuatorID.jl", calibrated, OURS, 1.6)]
    fig, ax = plt.subplots(figsize=(8, 3.2))
    drawn = [ax.plot([], [], color=c, lw=w, label=name)[0] for name, _, c, w in lines]
    values = [np.degrees(q[window, joint]) for _, q, _, _ in lines]
    ax.set_xlim(0, seconds)
    ax.set_ylim(min(map(np.min, values)) - 3, max(map(np.max, values)) + 9)
    ax.set_xlabel("s", fontsize=9)
    ax.set_ylabel(NAMES[joint].replace("_", " ") + ", degrees", fontsize=9)
    ax.legend(frameon=False, fontsize=8, loc="upper right", ncols=3)
    ax.spines[["top", "right"]].set_visible(False)
    score = ax.text(0.01, 0.97, "", transform=ax.transAxes, va="top", fontsize=9, color=INK)
    fig.tight_layout()
    steps = np.linspace(2, len(x), int(seconds * fps)).astype(int)

    def frame(n):
        for line, v in zip(drawn, values):
            line.set_data(x[:n], v[:n])
        off = [np.sqrt(np.mean((v[:n] - values[0][:n]) ** 2)) for v in values[1:]]
        score.set_text(f"error so far: official {off[0]:.1f} deg, ActuatorID.jl {off[1]:.1f} deg")
        return drawn

    FuncAnimation(fig, frame, frames=list(steps) + [steps[-1]] * fps * 2).save(path, writer=PillowWriter(fps=fps), dpi=90)


if __name__ == "__main__":
    scoreboard("docs/scoreboard.png")
    if len(sys.argv) > 1:
        animation(sys.argv[1], "docs/so101_replay.gif")
