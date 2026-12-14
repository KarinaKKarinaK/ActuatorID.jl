"""BAM's published values for this servo (STS3215, 7.4 V) on the SO-101 follower, nothing fitted.

    pip install better-actuator-models mujoco numpy
    python hardware/compare_bam.py score so101_new_calib.xml > hardware/results/so101_bam.md
    SUFFIX=_launch python hardware/compare_bam.py design so101_new_calib.xml   # commands_bam.csv, for sim_to_real_policy.sh

Runs BAM's own MuJoCo controller (https://github.com/Rhoban/bam), one per joint, with the
gain register of each servo (hardware/results/so101_registers.md) and the firmware's
acceleration profile. Scored on the logs of hardware/compare_tool_fits.py.
"""
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np
from bam import params
from bam.model import load_model
from bam.mujoco import MujocoController

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import replay_mujoco as rm  # noqa: E402
import sim_to_real_policy as policy  # noqa: E402
from compare_tool_fits import FOLLOWER, POSES  # noqa: E402

GAIN, VOLTAGE = [16, 32, 32, 16, 16, 16], 7.4
VALUES = Path(params.__path__[0]) / "feetech_sts3215_7_4V"


def replay(xml, name, profile, t, commands, angles0):
    model, _ = rm.load_model(xml)
    for motor in (model.actuator(n).id for n in rm.NAMES):  # BAM computes the torque itself
        model.actuator_gainprm[motor], model.actuator_biasprm[motor], model.actuator_biastype[motor] = 0, 0, 0
        model.actuator_gainprm[motor, 0] = 1
        model.actuator_forcelimited[motor] = model.actuator_ctrllimited[motor] = 0
    data = mujoco.MjData(model)
    address = [model.jnt_qposadr[model.joint(n).id] for n in rm.NAMES]
    data.qpos[address] = angles0
    mujoco.mj_forward(model, data)
    controllers = []
    for joint, gain in zip(rm.NAMES, GAIN):
        servo = load_model(str(VALUES / f"{name}.json"))
        servo.actuator.kp, servo.actuator.vin = gain, VOLTAGE
        servo.actuator.profile_acceleration = 254 * servo.actuator.ACCELERATION_UNIT if profile else None
        controllers.append(MujocoController(servo, joint, model, data))
    delay = servo.command_delay.value
    out, sample = np.zeros((len(t), len(rm.NAMES))), 0
    for step in range(int(t[-1] / rm.TIMESTEP) + 2):
        now = step * rm.TIMESTEP
        while sample < len(t) and t[sample] <= now:
            out[sample] = data.qpos[address]
            sample += 1
        latest = np.clip(np.searchsorted(t, now - delay, side="right") - 1, 0, len(t) - 1)
        for j, controller in enumerate(controllers):
            controller.set_q_target(rm.NAMES[j], commands[latest, j])
            controller.update()
        mujoco.mj_step(model, data)
    return out


def errors(job):
    name, profile, path = job
    pose = "mid" if "teleop" in path.stem else path.stem.split("_")[1]
    offset = (np.array(POSES[pose]) - np.array([rm.ZERO[n] for n in rm.NAMES])) * 2 * np.pi / 4096
    log = np.genfromtxt(path, delimiter=",", names=True)
    commands, angles = (np.column_stack([log[f"{kind}_{n}"] for n in rm.NAMES]) + offset for kind in ("command", "angle"))
    return 1000 * (replay(sys.argv[2], name, profile, log["t"], commands, angles[0]) - angles)[:, :5]


if __name__ == "__main__":
    if sys.argv[1] == "design":  # the same design as for the other tools, with BAM as the simulator
        policy.load_model = lambda xml, fitted: (xml, None)
        policy.replay_with = lambda xml, _, t, commands, angles0, ramp: replay(xml, "m6", True, t, commands, angles0)
        t, path = policy.reference()
        commands, inside = policy.design(sys.argv[2], None, t, path)
        policy.write(policy.FOLDER / "commands_bam.csv", t, commands)
        print(f"bam: follows the reference in its own model to {inside:.1f} mrad RMS")
    else:
        print(f"BAM's published STS3215 values in its own MuJoCo controller, on {len(FOLLOWER)} logs of the follower")
        print("(`hardware/compare_bam.py`). Nothing is fitted to this arm. mrad RMS.\n")
        print("| BAM model | " + " | ".join(rm.NAMES[:5]) + " | five joints |\n|---|" + "---|" * 6)
        with ProcessPoolExecutor() as pool:
            for name, profile in (("m1", False), ("m6", False), ("m1", True), ("m6", True)):
                e = np.concatenate(list(pool.map(errors, [(name, profile, p) for p in FOLLOWER])))
                cells = " | ".join(f"{v:.1f}" for v in np.sqrt(np.mean(e**2, axis=0)))
                print(f"| {name}{', with its acceleration profile' if profile else ''} | {cells} | {np.sqrt(np.mean(e**2)):.1f} |", flush=True)
