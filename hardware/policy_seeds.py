"""Train the tracking policy with 10 seeds on each of three sets of follower values, and run every policy in all three models.

    python hardware/policy_seeds.py path/to/so101_new_calib.xml out/

Sets: the 2026-12-15 ActuatorID fit (hardware/logs_2026_12_15/manual/follower.toml, firmware ramp from the file),
the 2026-12-14 mixed fit (hardware/results/so101_calibrated_mixed_ramp.toml, ramp 39 rad/s^2), and mujoco.sysid
on the 2026-12-15 logs (hardware/results/so101_sysid_follower_2026_12_15.toml). Training and scoring as
hardware/learned_policy.py. Simulation only: no policy here ran on the real arm. Workers: AID_WORKERS, default a third of the cores.
Results: hardware/results/so101_policy_seeds.md.
"""
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
SETS = {"actuatorid_2026_12_15": (HERE / "logs_2026_12_15/manual/follower.toml", "fitted"),
        "actuatorid_2026_12_14_mixed": (HERE / "results/so101_calibrated_mixed_ramp.toml", 39.0),
        "mujoco_sysid_2026_12_15": (HERE / "results/so101_sysid_follower_2026_12_15.toml", "fitted")}


def job(args):
    xml, out, name, seed = args
    import learned_policy as lp
    sims = {n: lp.build(xml, str(v), 0.0, a) for n, (v, a) in SETS.items()}
    w = lp.train(sims[name], seed=seed)
    np.savez(f"{out}/policy_{name}_seed{seed}.npz", weights=w)
    return name, seed, {n: float(lp.tracking(s, w)) for n, s in sims.items()}


if __name__ == "__main__":
    xml, out = sys.argv[1:3]
    os.makedirs(out, exist_ok=True)
    rows = []
    with ProcessPoolExecutor(int(os.environ.get("AID_WORKERS", max(1, (os.cpu_count() or 4) // 3)))) as ex:
        for name, seed, scores in ex.map(job, [(xml, out, n, s) for n in SETS for s in range(10)]):
            rows.append({"trained_on": name, "seed": seed, **scores})
            print(name, seed, scores, flush=True)
    json.dump(rows, open(f"{out}/policies.json", "w"), indent=1)
    print("\n| Trained on | " + " | ".join(f"run in {n}" for n in SETS) + " |\n|---|" + "---|" * len(SETS))
    for n in SETS:
        r = [x for x in rows if x["trained_on"] == n]
        print(f"| {n} | " + " | ".join(f"{np.mean([x[m] for x in r]):.2f} +/- {np.std([x[m] for x in r]):.2f}" for m in SETS) + " |")
