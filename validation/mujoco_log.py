"""Log single-joint test moves of an SO-101 in MuJoCo, with the true parameters.

The fit in this package never sees MuJoCo's parameters. This script records what a
logger on the real arm would record (time, commanded angle, measured angle) and
writes the values the fit should find next to it, so the two can be compared.

    python validation/mujoco_log.py so101_new_calib.xml validation/data/stock_500hz 500
    python validation/mujoco_log.py so101_new_calib.xml validation/data/soft_500hz 500 17.8 0

Arguments: the model file, the output folder, the log rate in Hz (default 100) and,
optionally, a position and a velocity gain that replace the ones in the model.

The model is the official SO-101 description from TheRobotStudio
(github.com/TheRobotStudio/SO-ARM100, Simulation/SO101, Apache-2.0). It is not
copied into this repository. Needs `mujoco` and `numpy`. Contacts are switched off.
"""

import csv
import sys
from pathlib import Path

import mujoco
import numpy as np

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
RATE = 100.0  # log rate, Hz
TIMESTEP = 0.001  # physics step, s; fine enough that it does not shape the result
DURATION = 8.0  # s
AMPLITUDE = 0.5  # rad
ENCODER_STEP = 2 * np.pi / 4096  # the STS3215 reports 4096 counts per turn


def test_signal(time: float) -> float:
    """Same command as `test_signal` in the Julia package: four steps, then a sine sweep."""
    half = DURATION / 2
    if time < half:
        return AMPLITUDE * (0.0, 1.0, -0.5, 0.5)[min(3, int(4 * time / half))]
    s = time - half
    low, high = 0.2, 3.0
    return AMPLITUDE / 2 * np.sin(2 * np.pi * (low * s + (high - low) * s**2 / (2 * half)))


def slow_signal(time: float) -> float:
    """A slow back-and-forth at constant speed, where friction decides the tracking error."""
    speed, reach = 0.15, 0.3  # rad/s, rad
    phase = (speed * time) % (4 * reach)
    return phase - reach if phase < 2 * reach else 3 * reach - phase


def true_parameters(model: mujoco.MjModel, joint: str) -> dict[str, float]:
    """What the fit should find: MuJoCo's settings divided by the inertia the joint moves."""
    data = mujoco.MjData(model)
    joint_id = model.joint(joint).id
    dof = model.jnt_dofadr[joint_id]
    address = model.jnt_qposadr[joint_id]
    actuator = model.actuator(joint).id
    mujoco.mj_forward(model, data)
    mass = np.zeros((model.nv, model.nv))
    mujoco.mj_fullM(model, data, mass)
    inertia = mass[dof, dof]  # link inertia about the joint plus the rotor (armature)

    # gravity torque on this joint over its travel, written as a sine and a cosine part
    angles = np.linspace(-1.0, 1.0, 41)
    torque = []
    for angle in angles:
        data.qpos[:] = 0
        data.qvel[:] = 0
        data.qpos[address] = angle
        mujoco.mj_forward(model, data)
        torque.append(-data.qfrc_bias[dof])
    basis = np.column_stack([np.sin(angles), np.cos(angles)])
    gravity_sin, gravity_cos = np.linalg.lstsq(basis, np.array(torque), rcond=None)[0]

    return {
        "k": model.actuator_gainprm[actuator, 0] / inertia,
        "kv": -model.actuator_biasprm[actuator, 2] / inertia,
        "b": model.dof_damping[dof] / inertia,
        "c": model.dof_frictionloss[dof] / inertia,
        "limit": model.actuator_forcerange[actuator, 1] / inertia,
        "gravity_sin": gravity_sin / inertia,
        "gravity_cos": gravity_cos / inertia,
        "inertia": inertia,
    }


def record(model: mujoco.MjModel, joint: str, signal=test_signal, duration=DURATION) -> list[tuple[float, float, float]]:
    """Move one joint through the test signal while the others hold still."""
    data = mujoco.MjData(model)
    address = model.jnt_qposadr[model.joint(joint).id]
    actuator = model.actuator(joint).id
    mujoco.mj_forward(model, data)
    # let the arm settle under gravity before the log starts, as a real arm would have
    for _ in range(int(2.0 / model.opt.timestep)):
        mujoco.mj_step(model, data)
    steps_per_sample = round(1 / (RATE * model.opt.timestep))
    rows = []
    for sample in range(int(duration * RATE) + 1):
        time = sample / RATE
        command = signal(time) - signal(0.0)
        angle = round(data.qpos[address] / ENCODER_STEP) * ENCODER_STEP
        rows.append((time, command, angle))
        data.ctrl[actuator] = command  # held until the next sample, like a bus servo command
        for _ in range(steps_per_sample):
            mujoco.mj_step(model, data)
    return rows


def main() -> None:
    model = mujoco.MjModel.from_xml_path(sys.argv[1])
    folder = Path(sys.argv[2])
    folder.mkdir(parents=True, exist_ok=True)
    model.opt.timestep = TIMESTEP
    model.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    if len(sys.argv) > 3:
        global RATE
        RATE = float(sys.argv[3])
    if len(sys.argv) > 5:  # replace the motor gains of every joint
        kp, kv = float(sys.argv[4]), float(sys.argv[5])
        model.actuator_gainprm[:, 0] = kp
        model.actuator_biasprm[:, 1] = -kp
        model.actuator_biasprm[:, 2] = -kv
    names = ["k", "kv", "b", "c", "limit", "gravity_sin", "gravity_cos", "inertia"]
    with open(folder / "truth.csv", "w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["joint", *names])
        for joint in JOINTS:
            truth = true_parameters(model, joint)
            writer.writerow([joint, *(f"{truth[name]:.6g}" for name in names)])
            with open(folder / f"{joint}.csv", "w", newline="") as log:
                rows = csv.writer(log)
                rows.writerow(["t", "command", "angle"])
                rows.writerows((f"{t:.4f}", f"{u:.6f}", f"{a:.6f}") for t, u, a in record(model, joint))
            # a second, slow log of the same joint, to be fitted together with the first
            with open(folder / f"{joint}_slow.csv", "w", newline="") as log:
                rows = csv.writer(log)
                rows.writerow(["t", "command", "angle"])
                rows.writerows((f"{t:.4f}", f"{u:.6f}", f"{a:.6f}") for t, u, a in record(model, joint, slow_signal, 16.0))
    print(f"wrote {len(JOINTS)} logs at {RATE:g} Hz to {folder}")


if __name__ == "__main__":
    main()
