"""The same calibration with MuJoCo's own tool, for a head-to-head on real data.

Fits the actuators of the official SO-101 model with `mujoco.sysid` on the two real
whole-arm logs that `hardware/calibrate_so101.jl` uses, from the same starting
values, and writes the result in the same format, so that
`hardware/replay_mujoco.py --fitted` scores both on the logs kept out of the fit.
With a third argument `fit`, `mujoco.sysid` also fits a delay per joint, as a delay on
the predicted joint angle (its `SignalTransform`); without it, it fits none.

    python hardware/sysid_so101.py so101_new_calib.xml hardware/results/so101_sysid.toml
    python hardware/sysid_so101.py so101_new_calib.xml hardware/results/so101_sysid_fitdelay.toml fit

Needs `numpy` and `mujoco[sysid]` 3.10 or newer, below 4 (4 changed the interface).
"""

import sys
from pathlib import Path
import time

import mujoco
import numpy as np
from mujoco import sysid

NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
POSE = [2047, 1400, 2500, 2047, 2047, 2047]
ZERO = [2048, 2048, 2048, 2048, 2048, 1426]
POSES = {"mid": [2047, 1400, 2500, 2047, 2047, 2047], "high": [2047, 1700, 2200, 2047, 2047, 2047], "side": [2500, 1400, 2500, 2300, 2047, 2047]}
P_SETTING = [16, 32, 32, 16, 16, 16]
FIELDS = ("kp", "kv", "damping", "friction", "limit")


def main():
    offset = (np.array(POSE) - np.array(ZERO)) * 2 * np.pi / 4096
    spec = mujoco.MjSpec.from_file(sys.argv[1])
    spec.option.timestep = 0.001
    spec.option.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    for name in NAMES:
        spec.add_sensor(name=f"{name}_pos", type=mujoco.mjtSensor.mjSENS_JOINTPOS,
                        objtype=mujoco.mjtObj.mjOBJ_JOINT, objname=name)
    model = spec.compile()

    # the same start as hardware/calibrate_so101.jl
    data = mujoco.MjData(model)
    data.qpos[:] = offset
    mujoco.mj_forward(model, data)
    inertia = np.zeros((model.nv, model.nv))
    for i in range(model.nv):  # one column of the mass matrix at a time
        mujoco.mj_mulM(model, data, inertia[i], np.eye(model.nv)[i])
    start = {}
    for i, name in enumerate(NAMES):
        kp = 17.8 * P_SETTING[i] / 16
        limit = 42 * inertia[i, i]
        damping = limit / 4.6
        start[name] = dict(kp=kp, kv=max(0.057 * kp - damping, 0.1), damping=damping, friction=0.05, limit=limit)

    def setter(name, field):
        def apply(s, p):
            value = float(p.value[0])
            if field == "damping":
                s.joint(name).damping = [value, 0.0, 0.0]
            elif field == "friction":
                s.joint(name).frictionloss = value
            elif field == "limit":
                s.actuator(name).forcerange = [-value, value]
            else:
                actuator = s.actuator(name)
                gain, bias = np.array(actuator.gainprm), np.array(actuator.biasprm)
                if field == "kp":
                    gain[0], bias[1] = value, -value
                else:
                    bias[2] = -value
                actuator.gainprm, actuator.biasprm = gain, bias
        return apply

    def shared_armature(s, p):
        for name in NAMES:
            s.joint(name).armature = float(p.value[0])

    params = sysid.ParameterDict()
    params.add(sysid.Parameter("armature", nominal=0.028, min_value=0.0014, max_value=0.56, modifier=shared_armature))
    for name in NAMES:
        for field in FIELDS:
            guess = start[name][field]
            params.add(sysid.Parameter(f"{name}_{field}", nominal=guess, min_value=guess / 20, max_value=guess * 20,
                                       modifier=setter(name, field)))

    # an optional third argument: a file of fitted values whose delays are given to
    # mujoco.sysid, which cannot fit a delay itself. Each command is shifted by it.
    delays = dict.fromkeys(NAMES, 0.0)
    fit_delay = len(sys.argv) > 3 and sys.argv[3] == "fit"
    transform = None
    if fit_delay:
        transform = sysid.SignalTransform()
        for name in NAMES:
            params.add(sysid.Parameter(f"{name}_delay", nominal=0.02, min_value=0.0, max_value=0.1))
            transform.delay(f"{name}_pos", params[f"{name}_delay"])
    elif len(sys.argv) > 3 and sys.argv[3]:
        import tomllib
        with open(sys.argv[3], "rb") as file:
            delays = {joint["name"]: joint["delay"] for joint in tomllib.load(file)["joint"]}

    def sequences(label, spec, model, paths):
        states, controls, sensors = [], [], []
        for path in paths:
            # the pose from the file name (so101_high_big.csv: high), as hardware/more_logs.jl reads it; teleop runs are at mid
            pose = "mid" if "teleop" in path else Path(path).stem.split("_")[1]
            offset = (np.array(POSES.get(pose, POSE)) - np.array(ZERO)) * 2 * np.pi / 4096
            log = np.genfromtxt(path, delimiter=",", names=True)
            commands = np.column_stack([np.interp(log["t"] - delays[name], log["t"], log[f"command_{name}"]) for name in NAMES]) + offset
            angles = np.column_stack([log[f"angle_{name}"] for name in NAMES]) + offset
            states.append(sysid.create_initial_state(model, angles[0], np.zeros(model.nv), np.zeros(model.na)))
            controls.append(sysid.TimeSeries(log["t"], commands))
            sensors.append(sysid.TimeSeries.from_names(log["t"], angles, model))
        return sysid.ModelSequences(label, spec, [f"{label}{i}" for i in range(len(paths))], states, controls, sensors)

    # an optional fourth argument: the logs to fit, separated by commas (mid, high or side pose, from the name)
    paths = sys.argv[4].split(",") if len(sys.argv) > 4 else [f"hardware/logs/so101_arm_{move}.csv" for move in ("small", "big")]
    groups = [sequences("so101", spec, model, paths)]
    # an optional fifth argument: logs recorded with 250 g in the gripper, fitted with that
    # mass in the model, placed as hardware/calibrate_so101_loads.jl and replay_mujoco.py place it
    if len(sys.argv) > 5:
        held = mujoco.MjSpec.from_file(sys.argv[1])
        held.option.timestep = 0.001
        held.option.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
        for name in NAMES:
            held.add_sensor(name=f"{name}_pos", type=mujoco.mjtSensor.mjSENS_JOINTPOS,
                            objtype=mujoco.mjtObj.mjOBJ_JOINT, objname=name)
        hand = model.body(model.jnt_bodyid[model.joint("wrist_roll").id]).name
        body = held.body(hand).add_body(name="payload", pos=[0.0, 0.0, -0.08])
        body.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.01, 0, 0], mass=0.25, contype=0, conaffinity=0)
        groups.append(sequences("held", held, held.compile(), sys.argv[5].split(",")))
    residual_fn = sysid.build_residual_fn(models_sequences=groups, modify_residual=transform.apply if transform else None)
    began = time.perf_counter()
    fitted, _ = sysid.optimize(initial_params=params, residual_fn=residual_fn, optimizer="mujoco", verbose=False)
    print(f"mujoco.sysid: {time.perf_counter() - began:.0f} s")
    if fit_delay:
        delays = {name: float(fitted[f"{name}_delay"].value[0]) for name in NAMES}
        print("delays (ms):", {name: round(1000 * d, 1) for name, d in delays.items()})

    with open(sys.argv[2], "w") as file:
        for name in NAMES:
            file.write(f'[[joint]]\nname = "{name}"\n')
            for field in FIELDS:
                file.write(f"{field} = {fitted[f'{name}_{field}'].value[0]:.10g}\n")
            file.write(f"delay = {delays[name]:.10g}\narmature = {fitted['armature'].value[0]:.10g}\n\n")
            print(name, " ".join(f"{field} {fitted[f'{name}_{field}'].value[0]:.3g}" for field in FIELDS))


if __name__ == "__main__":
    main()
