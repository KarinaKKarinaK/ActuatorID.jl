"""Make the README figures: the scoreboard chart and the replay animation.

    python docs/make_figures.py so101_new_calib.xml

`so101_new_calib.xml` is the official SO-101 MuJoCo model (TheRobotStudio/SO-ARM100).
The chart numbers are copied from docs/RESULTS_REAL.md and docs/RESULTS_SIM.md, where
each has the script that measures it. The animation replays teleoperation run 2 of the
real arm, which is in no fit, with the official values and with the calibrated ones.
Needs mujoco, numpy, matplotlib and pillow.
"""
import sys
import tomllib

import matplotlib.pyplot as plt
import mujoco
import numpy as np

NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
ZERO = np.array([2048, 2048, 2048, 2048, 2048, 1426])
POSE = np.array([2047, 1400, 2500, 2047, 2047, 2047])
TIMESTEP = 0.001
INK, MUTED, OURS, OTHER, BASE = "#1f2328", "#6e7781", "#0969da", "#bf8700", "#d0d7de"


def scoreboard(path):
    tests = ["Step moves\n38 logs, next day", "Hand-moved leader\n5 runs", "250 g in the gripper, 3 logs\nfitted with payload logs"]
    bars = {  # mrad RMS, all joints, in MuJoCo, on logs in no fit
        "Official model": ([50.9, 40.5, 35.7], BASE),
        "mujoco.sysid": ([12.9, 8.0, np.nan], "#f2cc60"),
        "mujoco.sysid + our delays": ([9.1, 7.2, 10.5], OTHER),
        "ActuatorID.jl": ([8.3, 6.2, 8.6], OURS),
    }
    fig, (ax, bam) = plt.subplots(1, 2, figsize=(10, 3.6), gridspec_kw={"width_ratios": [3, 1.25]})
    width = 0.2
    for k, (label, (values, color)) in enumerate(bars.items()):
        x = np.arange(len(tests)) + (k - 1.5) * width
        ax.bar(x, values, width, color=color, label=label)
        for xi, v in zip(x, values):
            ax.text(xi, (0 if np.isnan(v) else v) + 1, "not run" if np.isnan(v) else f"{v:.1f}",
                    ha="center", fontsize=7.5, color=INK if not np.isnan(v) else MUTED, rotation=0 if not np.isnan(v) else 90)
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


def load_model(xml, fitted):
    model = mujoco.MjModel.from_xml_path(xml)
    model.opt.timestep = TIMESTEP
    model.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    delay = np.zeros(len(NAMES))
    if fitted:
        with open(fitted, "rb") as file:
            for joint in tomllib.load(file)["joint"]:
                dof = model.jnt_dofadr[model.joint(joint["name"]).id]
                a = model.actuator(joint["name"]).id
                model.dof_armature[dof], model.dof_damping[dof] = joint["armature"], joint["damping"]
                model.dof_frictionloss[dof] = joint["friction"]
                model.actuator_gainprm[a, 0], model.actuator_biasprm[a, 1] = joint["kp"], -joint["kp"]
                model.actuator_biasprm[a, 2] = -joint["kv"]
                model.actuator_forcerange[a] = [-joint["limit"], joint["limit"]]
                delay[NAMES.index(joint["name"])] = joint["delay"]
    return model, delay


def replay(model, delay, t, commands, angles):
    """Joint angles at the log's times, as hardware/replay_mujoco.py computes them."""
    address = [model.jnt_qposadr[model.joint(n).id] for n in NAMES]
    motor = [model.actuator(n).id for n in NAMES]
    data = mujoco.MjData(model)
    data.qpos[address] = angles[0]
    out, sample = np.zeros_like(angles), 0
    for step in range(int(t[-1] / TIMESTEP) + 2):
        while sample < len(t) and t[sample] <= step * TIMESTEP:
            out[sample] = data.qpos[address]
            sample += 1
        latest = np.clip(np.searchsorted(t, step * TIMESTEP - delay, side="right") - 1, 0, len(t) - 1)
        data.ctrl[motor] = commands[latest, np.arange(len(NAMES))]
        mujoco.mj_step(model, data)
    return out


def animation(xml, path, log_path="hardware/logs_teleop/so101_teleop2.csv", seconds=8.0, fps=15):
    log = np.genfromtxt(log_path, delimiter=",", names=True)
    offset = (POSE - ZERO) * 2 * np.pi / 4096
    t = log["t"]
    commands = np.column_stack([log[f"command_{n}"] for n in NAMES]) + offset
    angles = np.column_stack([log[f"angle_{n}"] for n in NAMES]) + offset
    official = replay(*load_model(xml, None), t, commands, angles)
    model, delay = load_model(xml, "hardware/results/so101_calibrated_mixed.toml")
    calibrated = replay(model, delay, t, commands, angles)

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
    animation(sys.argv[1], "docs/so101_replay.gif")
