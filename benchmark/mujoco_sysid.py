"""The same whole-arm identification with MuJoCo's own tool, for a head-to-head.

Uses `mujoco.sysid` on the log that `validation/validate_arm.jl` fits: all six SO-101
joints moving for 10 seconds, angles rounded to the encoder resolution. The same
values are identified (damping, friction loss, position gain and force range per
joint, and one rotor inertia), starting from the same first guess, which
`validation/validate_arm.jl` writes to `start.toml`.

This comparison favours MuJoCo's tool: the log was produced by MuJoCo with the same
time step, so its model class contains the truth exactly.

    python benchmark/mujoco_sysid.py so101_new_calib.xml validation/data/arm

Needs `mujoco` 3.10 or newer and `numpy`.
"""

import sys
import time
import tomllib
from pathlib import Path

import mujoco
import numpy as np
from mujoco import sysid

FIELDS = ("kp", "damping", "friction", "limit", "armature")


def main():
    folder = Path(sys.argv[2])
    with open(folder / "arm.toml", "rb") as file:
        truth = {joint["name"]: joint for joint in tomllib.load(file)["joint"]}
    with open(folder / "start.toml", "rb") as file:
        start = {joint["name"]: joint for joint in tomllib.load(file)["joint"]}
    names = list(truth)

    spec = mujoco.MjSpec.from_file(sys.argv[1])
    spec.option.timestep = 0.001
    spec.option.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    for name in names:
        spec.add_sensor(name=f"{name}_pos", type=mujoco.mjtSensor.mjSENS_JOINTPOS,
                        objtype=mujoco.mjtObj.mjOBJ_JOINT, objname=name)
    model = spec.compile()

    log = np.genfromtxt(folder / "log.csv", delimiter=",", names=True)
    control = np.column_stack([log[f"command_{name}"] for name in names])
    angles = np.column_stack([log[f"angle_{name}"] for name in names])
    initial_state = sysid.create_initial_state(model, angles[0], np.zeros(model.nv), np.zeros(model.na))
    control_ts = sysid.TimeSeries(log["t"], control)
    sensor_ts = sysid.TimeSeries.from_names(log["t"], angles, model)

    def setter(name, field):
        def apply(s, p):
            value = float(p.value[0])
            if field == "armature":
                s.joint(name).armature = value
            elif field == "damping":
                s.joint(name).damping = [value, 0.0, 0.0]
            elif field == "friction":
                s.joint(name).frictionloss = value
            elif field == "kp":
                actuator = s.actuator(name)
                gain, bias = np.array(actuator.gainprm), np.array(actuator.biasprm)
                gain[0], bias[1], bias[2] = value, -value, 0.0
                actuator.gainprm, actuator.biasprm = gain, bias
            else:
                s.actuator(name).forcerange = [-value, value]
        return apply

    def shared_armature(s, p):
        for name in names:
            s.joint(name).armature = float(p.value[0])

    # one rotor inertia for all joints, as in the Julia fit (the motors are the same)
    params = sysid.ParameterDict()
    guess = float(np.mean([start[name]["armature"] for name in names]))
    params.add(sysid.Parameter("armature", nominal=guess, min_value=guess / 20, max_value=guess * 20,
                               modifier=shared_armature))
    for name in names:
        for field in FIELDS[:-1]:
            guess = max(start[name][field], 1e-4)
            params.add(sysid.Parameter(f"{name}_{field}", nominal=guess, min_value=guess / 20,
                                       max_value=guess * 20, modifier=setter(name, field)))

    sequences = sysid.ModelSequences("so101", spec, "whole_arm", initial_state, control_ts, sensor_ts)
    residual_fn = sysid.build_residual_fn(models_sequences=[sequences])
    began = time.perf_counter()
    fitted, result = sysid.optimize(initial_params=params, residual_fn=residual_fn, optimizer="mujoco", verbose=False)
    seconds = time.perf_counter() - began

    print(f"mujoco.sysid: {seconds:.0f} s")
    print(f" armature  {100 * (fitted['armature'].value[0] - truth[names[0]]['armature']) / truth[names[0]]['armature']:+.1f}%")
    for field in FIELDS[:-1]:
        errors = [100 * (fitted[f"{name}_{field}"].value[0] - truth[name][field]) / truth[name][field] for name in names]
        print(f" {field:9s} " + " ".join(f"{e:+.1f}%" for e in errors))


if __name__ == "__main__":
    main()
