"""mujoco.sysid with the firmware ramp limit as a FITTED parameter (blind: no value handed in).
Same as ActuatorID.jl/benchmark/sysid_ramp/fit_sysid.py (same parameters, bounds, starts, optimizer 'mujoco',
stage A output delay, stage B command delay from A) plus the ramp limit, fitted in log space
(log rad/s^2, bounds log 5 to log 200) through sysid's own `custom_rollout` hook: the rollout gets each
finite-difference column's ParameterDict, applies actuatorid.FirmwareRamp (common.ramp_series, batched here)
to the controls with that column's limit, then calls sysid's own sysid_rollout.
MODE: shared (one limit for all joints) or joint (one per joint, gripper too): the limit is fitted.
      fixed:20, fixed:80, fixed:none: the outer screen (as ActuatorID's fit_acceleration candidates), limit frozen, no ramp for none.
Limit start: start 0 at the geometric middle of the bounds (31.6), start k > 0 log-uniform in 5..200 (seed 2000+k).
    SO101_XML=... python fit_blind.py SET START MODE
Read-only use of the ActuatorID repo (imports benchmark/sysid_ramp/common.py). SYSID_THREADS (default 1) threads per fit."""
import os, sys, time
from pathlib import Path
REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "benchmark/sysid_ramp"))
import mujoco
import numpy as np
from mujoco import sysid
from mujoco.sysid._src.trajectory import sysid_rollout
from common import SETS, NAMES, FIELDS, XML, H, load_log, start_values, controls, write_values

OUT = Path(__file__).resolve().parent / "fits_blind"
LO, HI = np.log(5.0), np.log(200.0)
THREADS = int(os.environ.get("SYSID_THREADS", 1))


def ramp_batch(u, start, accel):
    """common.ramp_series for several limit vectors at once. u (T, 6), accel (B, 6) -> (B, T, 6). Same arithmetic."""
    a = np.asarray(accel, float)
    goal = np.broadcast_to(np.asarray(start, float), a.shape).copy()
    speed = np.zeros_like(a)
    out = np.empty((a.shape[0],) + u.shape)
    for k in range(u.shape[0]):
        gap = u[k] - goal
        wanted = np.sign(gap) * np.minimum(np.sqrt(2 * a * np.abs(gap)), np.abs(gap) / H)
        speed += np.clip(wanted - speed, -a * H, a * H)
        goal = goal + speed * H
        out[:, k] = goal
    return out


def limits_of(P, mode):
    if mode == "fixed:none":
        return np.full(6, np.inf)
    if mode == "shared" or mode.startswith("fixed"):
        return np.full(6, np.exp(float(P["ramp"].value[0])))
    return np.exp(np.array([float(P[f"{n}_ramp"].value[0]) for n in NAMES]))


def make_rollout(mode):
    cache = {}

    def rollout(models, datas, control_signal, initial_states, param_dicts, **kw):
        if mode == "fixed:none":
            return sysid_rollout(models=models, datas=datas, control_signal=control_signal, initial_states=initial_states, **kw)
        lim = np.array([limits_of(p, mode) for p in param_dicts])
        new = []
        groups = {}
        for i, (c, s) in enumerate(zip(control_signal, initial_states)):
            key = (c.data.shape, c.data[:50].tobytes(), np.asarray(s).tobytes())
            groups.setdefault(key, []).append(i)
        out = [None] * len(control_signal)
        for key, idx in groups.items():
            c, s = control_signal[idx[0]], np.asarray(initial_states[idx[0]])
            need = [i for i in idx if (key, lim[i].tobytes()) not in cache]
            if need:
                uniq = np.unique(lim[need], axis=0)
                r = ramp_batch(c.data, s[1:7], uniq)
                for b, l in enumerate(uniq):
                    cache[(key, l.tobytes())] = r[b]
            for i in idx:
                out[i] = sysid.TimeSeries(c.times, cache[(key, lim[i].tobytes())], c.signal_mapping)
        if len(cache) > 400:
            cache.clear()
        return sysid_rollout(models=models, datas=datas, control_signal=out, initial_states=initial_states, **kw)
    return rollout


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


def main(name, k, mode):
    logs = [load_log(p) for p in SETS[name]["train"]]
    start, base = start_values(k)
    lim0 = np.sqrt(5.0 * 200.0) if k == 0 else float(np.exp(np.random.default_rng(2000 + k).uniform(LO, HI)))

    spec = mujoco.MjSpec.from_file(XML)
    spec.option.timestep = H
    spec.option.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    for n in NAMES:
        spec.add_sensor(name=f"{n}_pos", type=mujoco.mjtSensor.mjSENS_JOINTPOS, objtype=mujoco.mjtObj.mjOBJ_JOINT, objname=n)
    model = spec.compile()
    assert model.nq == 6 and [model.joint(i).name for i in range(6)] == NAMES and [model.actuator(i).name for i in range(6)] == NAMES

    def params(init, with_delay):
        P = sysid.ParameterDict()
        a0 = base[0]["armature"]
        P.add(sysid.Parameter("armature", nominal=init["armature"], min_value=a0 / 20, max_value=a0 * 20, modifier=shared_armature))
        for i, n in enumerate(NAMES):
            for f in FIELDS:
                g = base[i][f]
                P.add(sysid.Parameter(f"{n}_{f}", nominal=float(np.clip(init[n][f], g / 20, g * 20)), min_value=g / 20, max_value=g * 20, modifier=setter(n, f)))
        if mode.startswith("fixed"):
            v = 1.0 if mode == "fixed:none" else float(np.log(float(mode.split(":")[1])))
            P.add(sysid.Parameter("ramp", nominal=v, min_value=v - 1, max_value=v + 1, frozen=True))
        elif mode == "shared":
            P.add(sysid.Parameter("ramp", nominal=float(np.log(init["ramp"][0])), min_value=LO, max_value=HI))
        else:
            for i, n in enumerate(NAMES):
                P.add(sysid.Parameter(f"{n}_ramp", nominal=float(np.log(init["ramp"][i])), min_value=LO, max_value=HI))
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
            steps, u = controls(log, cmd_delay, None)  # delayed commands, unramped; the ramp is applied in the rollout
            states.append(sysid.create_initial_state(model, log["angles"][0], np.zeros(model.nv), np.zeros(model.na)))
            ctrls.append(sysid.TimeSeries(steps, u))
            sens.append(sysid.TimeSeries.from_names(log["t"], log["angles"], model))
        return [sysid.ModelSequences("so101", spec, [f"s{i}" for i in range(len(logs))], states, ctrls, sens)]

    def run(init, cmd_delay, with_delay):
        P, tr = params(init, with_delay)
        fn = sysid.build_residual_fn(models_sequences=seqs(cmd_delay), modify_residual=tr.apply if tr else None,
                                     custom_rollout=make_rollout(mode), n_threads=THREADS)
        fitted, res = sysid.optimize(initial_params=P, residual_fn=fn, optimizer="mujoco", verbose=False, **({"max_iters": int(os.environ["SYSID_MAXITERS"])} if "SYSID_MAXITERS" in os.environ else {}))
        vals = [{**{f: float(fitted[f"{n}_{f}"].value[0]) for f in FIELDS}, "armature": float(fitted["armature"].value[0]),
                 "delay": float(fitted[f"{n}_delay"].value[0]) if with_delay else float(cmd_delay[i])} for i, n in enumerate(NAMES)]
        return vals, limits_of(fitted, mode)

    init = {"armature": start[0]["armature"], "ramp": np.full(6, lim0), **{n: start[i] for i, n in enumerate(NAMES)}}
    tag = f"blind_{mode.replace(':', '')}_{name}_s{k}"
    t0 = time.time()
    A, limA = run(init, np.zeros(6), True)
    write_values(OUT / f"{tag}_A.toml", A, limA, "output", f"ramp fitted from {lim0:.1f}, output delay, {time.time()-t0:.0f} s")
    t1 = time.time()
    initB = {"armature": A[0]["armature"], "ramp": limA, **{n: A[i] for i, n in enumerate(NAMES)}}
    B, limB = run(initB, np.array([v["delay"] for v in A]), False)
    write_values(OUT / f"{tag}_B.toml", B, limB, "command", f"ramp fitted, command delay from A, {time.time()-t1:.0f} s")
    print(tag, f"A {t1-t0:.0f} s, B {time.time()-t1:.0f} s, start limit {lim0:.1f}, limit A", np.round(limA, 1).tolist(),
          "B", np.round(limB, 1).tolist(), "delays ms", [round(1000 * v["delay"], 1) for v in A], flush=True)


if __name__ == "__main__":
    main(sys.argv[1], int(sys.argv[2]), sys.argv[3])
