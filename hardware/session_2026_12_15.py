"""Every number of hardware/results/so101_session_2026-12-15.md, from hardware/logs_2026_12_15.

    PYTHONPATH=python python hardware/session_2026_12_15.py

Fits are the `--record` fits in manual/<arm>.toml; the package simulator scores the held-out logs.
"""
import json
import sys
import tomllib
from pathlib import Path

import numpy as np

R = Path(__file__).parent
sys.path.insert(0, str(R))
import learned_policy as lp  # noqa: E402

L = R / "logs_2026_12_15"
N = lp.NAMES
rms = lambda e, axis=None: 1000 * np.sqrt(np.mean(np.square(e), axis=axis))  # noqa: E731
load = lambda p: np.genfromtxt(p, delimiter=",", names=True)  # noqa: E731
cols = lambda g, k: np.column_stack([g[f"{k}_{n}"] for n in N])  # noqa: E731


def tracking(p):  # policy tracking error after the first second, against the path of the log's seed
    g = load(p)
    path = lp.Policy(np.zeros((len(N), len(lp.SCALE))), seed=int(p.stem.split("_")[-1]))
    e = cols(g, "angle") - np.array([path.target(t) for t in g["t"]])
    return rms(e[g["t"] >= 1.0])


print("Fit on fresh recordings, error on the log the fit leaves out (mid_random2), mrad RMS.\n")
print("| Arm | No actuator model | Fitted | Fitted, per joint |\n|---|---|---|---|")
values = {}
for arm in ("follower", "leader"):
    g = load(L / "manual" / f"{arm}_logs" / "mid_random2.csv")
    values[arm] = {j["name"]: j for j in tomllib.loads((L / "manual" / f"{arm}.toml").read_text())["joint"]}
    held = np.array([values[arm][n]["heldout_mrad"] for n in N])
    print(f"| {arm} | {rms(cols(g, 'command') - cols(g, 'angle')):.1f} | {np.sqrt(np.mean(held ** 2)):.1f} | {' / '.join(f'{v:.1f}' for v in held)} |")

runs = [load(p) for p in sorted((L / "repeats").glob("follower_repeat_*.csv"))]
tg = np.arange(0.0, min(g["t"][-1] for g in runs), 0.01)
B = np.stack([np.column_stack([np.interp(tg, g["t"], g[f"angle_{n}"]) for n in N]) for g in runs])
sd = 1000 * B.std(0, ddof=1)
print(f"\nRepeatability floor: {len(runs)} runs of one command, spread between runs (standard deviation), mrad.\n")
print("| All joints | " + " | ".join(N) + " |\n" + "|---" * (len(N) + 1) + "|")
print(f"| {np.sqrt(np.mean(sd ** 2)):.1f} | " + " | ".join(f"{v:.1f}" for v in np.sqrt(np.mean(sd ** 2, axis=0))) + " |")

print("\nLearned policies on the follower, blinded. Tracking error after the first second, mrad.\n")
first = json.loads((L / "follower_policy" / "blind" / "mapping.json").read_text())["letters"]
print("First test, mean of 3 paths:\n\n| Policy | mrad |\n|---|---|")
for letter, v in first.items():
    print(f"| {v['policy']} | {np.mean([tracking(p) for p in sorted((L / 'follower_policy').glob(f'real_blind_{letter}_*.csv'))]):.1f} |")
blocks = []
for d in sorted(L.glob("policy_retest*")):
    key = json.loads((d / "key.json").read_text())
    blocks.append({name: np.mean([tracking(p) for p in sorted(d.glob(f"real_{letter}_*.csv"))]) for letter, name in key.items()})
print(f"\nRetest, {len(blocks)} blocks of 3 paths:\n\n| Policy | Mean | Blocks | Lowest in |\n|---|---|---|---|")
for name in blocks[0]:
    v = [b[name] for b in blocks]
    print(f"| {name} | {np.mean(v):.1f} | {min(v):.1f} to {max(v):.1f} | {sum(min(b, key=b.get) == name for b in blocks)} of {len(blocks)} |")

print("\nThe 14 Dec policies on 14 Dec (hardware/policy_launch, paths 1 to 3), scored the same way:\n")
print("| Policy | mrad |\n|---|---|")
for name in ("actuatorid_mixed", "mujoco_sysid_mixed"):
    print(f"| {name} | {np.mean([tracking(R / 'policy_launch' / f'real_learned_{name}_{k}.csv') for k in (1, 2, 3)]):.1f} |")

import actuatorid  # noqa: E402  starts Julia

print("\nLocked held-out test (more/<arm>_heldout_b), mean mrad RMS over the six logs.\n")
print("| Arm | Values | All joints | " + " | ".join(N) + " |\n|---|---|---" + "|---" * len(N) + "|")
mixed = {j["name"]: j for j in tomllib.loads((R / "results" / "so101_calibrated_mixed_ramp.toml").read_text())["joint"]}
for arm in ("follower", "leader"):
    logs = [load(p) for p in sorted((L / "more" / f"{arm}_heldout_b").glob("*_random*.csv"))]
    rows = {"no actuator model": [rms(cols(g, "command") - cols(g, "angle"), 0) for g in logs]}
    for label, v, acc in (("today's `--record` fit", values[arm], None), ("14 Dec mixed fit, ramp 39", mixed, 39.0)):
        if arm == "leader" and acc:
            continue
        j = [v[n] for n in N]
        ramp = [acc or v[n].get("acceleration", np.inf) for n in N]
        rows[label] = [rms(actuatorid.simulate_arm(str(Path(actuatorid.__file__).parent / "so101.toml"), j, g["t"], cols(g, "command"), cols(g, "angle")[0], acceleration=ramp) - cols(g, "angle"), 0) for g in logs]
    for label, per in rows.items():
        whole = np.mean([np.sqrt(np.mean(p ** 2)) for p in per])
        print(f"| {arm} | {label} | {whole:.1f} | " + " | ".join(f"{x:.1f}" for x in np.mean(per, 0)) + " |")
