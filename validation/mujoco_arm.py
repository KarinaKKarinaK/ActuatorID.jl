"""Export an arm from MuJoCo for whole-arm identification, with reference values.

Writes three files into the output folder:

- `arm.toml`: the rigid body description the Julia code needs (how the links are
  connected, their masses, centres of mass and inertias) and the true motor and
  friction values of every joint, for comparison after a fit.
- `dynamics.csv`: random joint states with MuJoCo's mass matrix and bias forces,
  used to test the Julia rigid body dynamics.
- `log.csv`: all joints moving at once through staggered test signals, sampled as
  a logger on the real arm would.

    python validation/mujoco_arm.py so101_new_calib.xml validation/data/arm 17.8 0 --slow

The two numbers are a position and a velocity gain that replace the ones in the
model; `--slow` also writes `log_slow.csv`, a second log of slow moves. The model is the official SO-101 description from TheRobotStudio
(github.com/TheRobotStudio/SO-ARM100, Simulation/SO101, Apache-2.0); the link data
written to `arm.toml` is derived from it. Needs `mujoco` and `numpy`. Bodies without
a joint are merged into the link they ride on. Contacts are switched off for the log,
and every joint's test move is centred so that it stays clear of the joint limits.
"""

import sys
from pathlib import Path

import mujoco
import numpy as np

RATE = 500.0  # log rate, Hz
TIMESTEP = 0.001  # physics step, s
DURATION = 10.0  # s
ENCODER_STEP = 2 * np.pi / 4096
STATES = 40  # random states for the dynamics reference


def rotation(quat):
    matrix = np.zeros(9)
    mujoco.mju_quat2Mat(matrix, quat)
    return matrix.reshape(3, 3)


def links(model):
    """One link per joint: fixed bodies are merged into the jointed body they hang from."""
    jointed = {int(model.jnt_bodyid[j]): j for j in range(model.njnt)}

    def to_owner(body):
        """Pose of `body` in the frame of its nearest jointed ancestor (or the world)."""
        position, orientation = np.zeros(3), np.eye(3)
        while body != 0 and body not in jointed:
            position = model.body_pos[body] + rotation(model.body_quat[body]) @ position
            orientation = rotation(model.body_quat[body]) @ orientation
            body = int(model.body_parentid[body])
        return body, position, orientation

    result = {}
    for body, joint in jointed.items():
        assert model.jnt_type[joint] == mujoco.mjtJoint.mjJNT_HINGE and not model.jnt_pos[joint].any()
        owner, position, orientation = to_owner(int(model.body_parentid[body]))
        result[body] = {
            "name": model.joint(joint).name,
            "parent": -1 if owner == 0 else jointed[owner],
            "position": position + orientation @ model.body_pos[body],
            "rotation": orientation @ rotation(model.body_quat[body]),
            "axis": model.jnt_axis[joint].copy(),
            "parts": [],
        }
    # every body with mass goes to the link that carries it
    for body in range(1, model.nbody):
        owner, position, orientation = (body, np.zeros(3), np.eye(3)) if body in jointed else to_owner(body)
        if owner == 0 or model.body_mass[body] == 0:
            continue
        frame = orientation @ rotation(model.body_iquat[body])
        result[owner]["parts"].append((
            model.body_mass[body],
            position + orientation @ model.body_ipos[body],
            frame @ np.diag(model.body_inertia[body]) @ frame.T,
        ))
    for link in result.values():
        mass = sum(part[0] for part in link["parts"])
        com = sum(part[0] * part[1] for part in link["parts"]) / mass
        inertia = np.zeros((3, 3))
        for part_mass, part_com, part_inertia in link["parts"]:
            d = part_com - com
            inertia += part_inertia + part_mass * (d @ d * np.eye(3) - np.outer(d, d))
        link.update(mass=mass, com=com, inertia=inertia)
    return [result[body] for body in sorted(result, key=lambda b: jointed[b])]


def numbers(values):
    return "[" + ", ".join(f"{v:.10g}" for v in np.ravel(values)) + "]"


def write_arm(model, path):
    with open(path, "w") as file:
        file.write(f"gravity = {numbers(model.opt.gravity)}\n")
        for joint, link in enumerate(links(model)):
            actuator = actuator_of(model, joint)
            dof = model.jnt_dofadr[joint]
            file.write(f"""
[[joint]]
name = "{link['name']}"
parent = {link['parent'] + 1}
position = {numbers(link['position'])}
rotation = {numbers(link['rotation'])}
axis = {numbers(link['axis'])}
mass = {link['mass']:.10g}
com = {numbers(link['com'])}
inertia = {numbers(link['inertia'])}
# true motor and friction values, for comparison after a fit
kp = {model.actuator_gainprm[actuator, 0]:.10g}
kv = {-model.actuator_biasprm[actuator, 2]:.10g}
damping = {model.dof_damping[dof]:.10g}
friction = {model.dof_frictionloss[dof]:.10g}
limit = {model.actuator_forcerange[actuator, 1]:.10g}
armature = {model.dof_armature[dof]:.10g}
""")


def write_dynamics(model, path):
    rng = np.random.default_rng(1)
    data = mujoco.MjData(model)
    rows = []
    for _ in range(STATES):
        data.qpos[:] = rng.uniform(model.jnt_range[:, 0], model.jnt_range[:, 1])
        data.qvel[:] = rng.uniform(-3, 3, model.nv)
        mujoco.mj_forward(model, data)
        mass = np.zeros((model.nv, model.nv))
        mujoco.mj_fullM(model, data, mass)
        mass -= np.diag(model.dof_armature)  # the Julia side adds the rotor inertia itself
        rows.append(np.concatenate([data.qpos, data.qvel, mass.ravel(), data.qfrc_bias]))
    n = model.nv
    header = ([f"q{i+1}" for i in range(n)] + [f"qd{i+1}" for i in range(n)] +
              [f"m{i+1}{j+1}" for i in range(n) for j in range(n)] + [f"bias{i+1}" for i in range(n)])
    np.savetxt(path, np.array(rows), delimiter=",", header=",".join(header), comments="", fmt="%.12g")


def actuator_of(model, joint):
    """Index of the actuator that drives a joint."""
    return next(a for a in range(model.nu) if model.actuator_trnid[a, 0] == joint)


def travel(model, joint):
    """Centre and size of the test move of a joint, kept clear of its limits."""
    low, high = model.jnt_range[joint]
    amplitude = min((0.5, 0.4, 0.4, 0.5, 0.6, 0.3)[joint % 6], (high - low) / 2 - 0.05)
    centre = float(np.clip(0.0, low + amplitude + 0.05, high - amplitude - 0.05))
    return centre, amplitude


def command(model, joint, time):
    """Steps then a sine sweep, shifted and scaled per joint so the joints move differently."""
    centre, amplitude = travel(model, joint)
    return centre + shape(joint, time, amplitude)


def shape(joint, time, amplitude):
    shift = 0.37 * joint
    half = DURATION / 2
    local = (time + shift) % DURATION
    if local < half:
        return amplitude * (0.0, 1.0, -0.5, 0.5)[min(3, int(4 * local / half))]
    s = local - half
    low, high = 0.2 + 0.05 * joint, 2.5
    return amplitude / 2 * np.sin(2 * np.pi * (low * s + (high - low) * s**2 / (2 * half)))


def slow_command(model, joint, time):
    """A slow back-and-forth at constant speed, shifted per joint, where friction decides the error."""
    centre, amplitude = travel(model, joint)
    reach, speed = 0.6 * amplitude, 0.12 + 0.02 * joint
    phase = (speed * time + 0.5 * reach * joint) % (4 * reach)
    return centre + (phase - reach if phase < 2 * reach else 3 * reach - phase)


def write_log(model, path, command=None, duration=DURATION):
    command = command or globals()["command"]
    model.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    data = mujoco.MjData(model)
    order = [actuator_of(model, j) for j in range(model.njnt)]
    data.ctrl[order] = [command(model, j, 0.0) for j in range(model.njnt)]
    for _ in range(int(3.0 / model.opt.timestep)):  # settle under gravity first
        mujoco.mj_step(model, data)
    steps = round(1 / (RATE * model.opt.timestep))
    names = [model.joint(j).name for j in range(model.njnt)]
    with open(path, "w") as file:
        file.write("t," + ",".join(f"command_{n}" for n in names) + "," + ",".join(f"angle_{n}" for n in names) + "\n")
        for sample in range(int(duration * RATE) + 1):
            time = sample / RATE
            commands = [command(model, j, time) for j in range(model.njnt)]
            angles = np.round(data.qpos / ENCODER_STEP) * ENCODER_STEP
            file.write(f"{time:.4f}," + ",".join(f"{v:.6f}" for v in commands) + "," +
                       ",".join(f"{v:.6f}" for v in angles) + "\n")
            data.ctrl[order] = commands
            for _ in range(steps):
                mujoco.mj_step(model, data)


def main():
    global RATE, ENCODER_STEP
    for option in sys.argv[3:]:  # --rate=1000 and --bits=17 set the log rate and the encoder resolution
        if option.startswith("--rate="):
            RATE = float(option[7:])
        if option.startswith("--bits="):
            ENCODER_STEP = 2 * np.pi / 2 ** int(option[7:])
    model = mujoco.MjModel.from_xml_path(sys.argv[1])
    model.opt.timestep = TIMESTEP
    numbers = [a for a in sys.argv[3:] if not a.startswith("--")]
    if len(numbers) >= 2:  # replace the motor gains of every joint
        kp, kv = float(numbers[0]), float(numbers[1])
        model.actuator_gainprm[:, 0] = kp
        model.actuator_biasprm[:, 1] = -kp
        model.actuator_biasprm[:, 2] = -kv
    folder = Path(sys.argv[2])
    folder.mkdir(parents=True, exist_ok=True)
    write_arm(model, folder / "arm.toml")
    write_dynamics(model, folder / "dynamics.csv")
    write_log(model, folder / "log.csv")
    if "--slow" in sys.argv:  # a second log of slow moves, to be fitted together with the first
        write_log(model, folder / "log_slow.csv", slow_command, 16.0)
    print(f"wrote arm.toml, dynamics.csv and log.csv to {folder}")


if __name__ == "__main__":
    main()
