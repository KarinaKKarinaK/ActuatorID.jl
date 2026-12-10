"""Put fitted values into the MuJoCo model and replay the log, to close the loop.

Reads `fitted.toml` (written by `validation/validate_arm.jl`), sets every joint's
armature, damping, friction loss, gains and force range in the official SO-101
model, replays the commands of `log.csv` and reports how far the joints end up from
the angles in the log. Those came from the model with its original values, so a
small difference means the fitted values reproduce the original arm.

    python validation/mujoco_check.py so101_new_calib.xml validation/data/arm

Needs `mujoco` and `numpy`, and Python 3.11 or newer for `tomllib`.
"""

import sys
import tomllib
from pathlib import Path

import mujoco
import numpy as np

TIMESTEP = 0.001


def main():
    model = mujoco.MjModel.from_xml_path(sys.argv[1])
    folder = Path(sys.argv[2])
    model.opt.timestep = TIMESTEP
    model.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    with open(folder / "fitted.toml", "rb") as file:
        fitted = tomllib.load(file)["joint"]
    for joint in fitted:
        dof = model.jnt_dofadr[model.joint(joint["name"]).id]
        actuator = model.actuator(joint["name"]).id
        model.dof_armature[dof] = joint["armature"]
        model.dof_damping[dof] = joint["damping"]
        model.dof_frictionloss[dof] = joint["friction"]
        model.actuator_gainprm[actuator, 0] = joint["kp"]
        model.actuator_biasprm[actuator, 1] = -joint["kp"]
        model.actuator_biasprm[actuator, 2] = -joint["kv"]
        model.actuator_forcerange[actuator] = [-joint["limit"], joint["limit"]]

    log = np.genfromtxt(folder / "log.csv", delimiter=",", names=True)
    names = [joint["name"] for joint in fitted]
    commands = np.column_stack([log[f"command_{name}"] for name in names])
    angles = np.column_stack([log[f"angle_{name}"] for name in names])
    steps = round((log["t"][1] - log["t"][0]) / TIMESTEP)

    data = mujoco.MjData(model)
    data.ctrl[:] = commands[0]
    for _ in range(int(3.0 / TIMESTEP)):  # settle under gravity, as the log did
        mujoco.mj_step(model, data)
    replay = np.zeros_like(angles)
    for sample in range(len(log)):
        replay[sample] = data.qpos
        data.ctrl[:] = commands[sample]
        for _ in range(steps):
            mujoco.mj_step(model, data)
    for i, name in enumerate(names):
        error = replay[:, i] - angles[:, i]
        print(f"{name:14s} rms {1000 * np.sqrt(np.mean(error**2)):.2f} mrad, largest {1000 * np.abs(error).max():.2f} mrad")


if __name__ == "__main__":
    main()
