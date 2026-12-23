"""mujoco.sysid given the same firmware ramp as ActuatorID and its own delay, applied the same way in fit and score.
Stage A: commands through FirmwareRamp(limit), delay fitted as an output delay (SignalTransform), as hardware/sysid_so101.py fit does.
Stage B: warm start from A, commands shifted by A's delays (a command delay, as every scorer applies it) then ramped; no output delay.
Same parameters, bounds (start/20 to start*20, shared armature) and optimizer ('mujoco') as hardware/sysid_so101.py.
Needs mujoco with mujoco.sysid.ParameterDict (3.10 has it). SET is follower_day1, follower_day2, leader or older26; START 0 to 4.
    SO101_XML=path/to/so101_new_calib.xml python benchmark/sysid_ramp/fit_sysid.py SET START [LIMIT]"""
import sys, time
import os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mujoco
import numpy as np
from mujoco import sysid
from common import SETS, NAMES, FIELDS, XML, OUT, H, load_log, start_values, controls, write_values

name, k = sys.argv[1], int(sys.argv[2])
limit = float(sys.argv[3]) if len(sys.argv) > 3 else 40.0  # what ActuatorID's screen picks on every set here
accel = np.full(6, limit)
logs = [load_log(p) for p in SETS[name]["train"]]
start, base = start_values(k)

spec = mujoco.MjSpec.from_file(XML)
spec.option.timestep = H
spec.option.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
for n in NAMES:
    spec.add_sensor(name=f"{n}_pos", type=mujoco.mjtSensor.mjSENS_JOINTPOS, objtype=mujoco.mjtObj.mjOBJ_JOINT, objname=n)
model = spec.compile()


def setter(n, field):
    def apply(s, p):
        v = float(p.value[0])
        if field == "damping": s.joint(n).damping = [v, 0.0, 0.0]
        elif field == "friction": s.joint(n).frictionloss = v
        elif field == "limit": s.actuator(n).forcerange = [-v, v]
        else:
            a = s.actuator(n); g, b = np.array(a.gainprm), np.array(a.biasprm)
            if field == "kp": g[0], b[1] = v, -v
            else: b[2] = -v
            a.gainprm, a.biasprm = g, b
    return apply


def shared_armature(s, p):
    for n in NAMES: s.joint(n).armature = float(p.value[0])


def params(init, with_delay):
    P = sysid.ParameterDict()
    a0 = base[0]["armature"]
    P.add(sysid.Parameter("armature", nominal=init["armature"], min_value=a0 / 20, max_value=a0 * 20, modifier=shared_armature))
    for i, n in enumerate(NAMES):
        for f in FIELDS:
            g = base[i][f]
            P.add(sysid.Parameter(f"{n}_{f}", nominal=float(np.clip(init[n][f], g / 20, g * 20)), min_value=g / 20, max_value=g * 20, modifier=setter(n, f)))
    tr = None
    if with_delay:
        tr = sysid.SignalTransform()
        for n in NAMES:
            P.add(sysid.Parameter(f"{n}_delay", nominal=init[n]["delay"], min_value=0.0, max_value=0.1))
            tr.delay(f"{n}_pos", P[f"{n}_delay"])
    return P, tr


def seqs(cmd_delay):
    states, ctrls, sens = [], [], []
    for log in logs:
        steps, u = controls(log, cmd_delay, accel)
        states.append(sysid.create_initial_state(model, log["angles"][0], np.zeros(model.nv), np.zeros(model.na)))
        ctrls.append(sysid.TimeSeries(steps, u))
        sens.append(sysid.TimeSeries.from_names(log["t"], log["angles"], model))
    return [sysid.ModelSequences("so101", spec, [f"s{i}" for i in range(len(logs))], states, ctrls, sens)]


def run(init, cmd_delay, with_delay):
    P, tr = params(init, with_delay)
    fn = sysid.build_residual_fn(models_sequences=seqs(cmd_delay), modify_residual=tr.apply if tr else None)
    fitted, res = sysid.optimize(initial_params=P, residual_fn=fn, optimizer="mujoco", verbose=False)
    vals = [{**{f: float(fitted[f"{n}_{f}"].value[0]) for f in FIELDS}, "armature": float(fitted["armature"].value[0]),
             "delay": float(fitted[f"{n}_delay"].value[0]) if with_delay else float(cmd_delay[i])} for i, n in enumerate(NAMES)]
    return vals


init = {"armature": start[0]["armature"], **{n: start[i] for i, n in enumerate(NAMES)}}
t0 = time.time()
A = run(init, np.zeros(6), True)
write_values(OUT / f"sys_{name}_s{k}_A.toml", A, accel, "output", f"ramp {limit}, output delay, {time.time()-t0:.0f} s")
t1 = time.time()
initB = {"armature": A[0]["armature"], **{n: A[i] for i, n in enumerate(NAMES)}}
B = run(initB, np.array([v["delay"] for v in A]), False)
write_values(OUT / f"sys_{name}_s{k}_B.toml", B, accel, "command", f"ramp {limit}, command delay from A, {time.time()-t1:.0f} s")
print(name, k, f"A {t1-t0:.0f} s, B {time.time()-t1:.0f} s, delays ms", [round(1000 * v["delay"], 1) for v in A], flush=True)
