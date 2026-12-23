"""The leader fit behind library:sts3215-leader: all of 2026-12-15's leader logs except the locked set.

    PYTHONPATH=python python hardware/leader_all_data.py --out OUT_DIR [--subsets] [--jobs 5] [--model so101_new_calib.xml]
    PYTHONPATH=python python hardware/leader_all_data.py --score VALUES.toml [VALUES.toml ...]

Fits `actuatorid-calibrate --out OUT_DIR/leader_all <the 26 logs in TRAIN> more/leader_heldout_b/mid_random30.csv`
(the last log is the calibrate test log, not fitted), then scores the values on the locked set
(more/leader_heldout_b, the six random logs): mrad RMS per log over all joints and samples, mean over
the six. With --subsets it also fits 5 random 70% subsets of TRAIN (seeds 1 to 5), picked as
`sorted(random.sample(TRAIN, 18))` after `random.seed(seed)`, in the order of TRAIN below. Each
fit runs on one Julia thread, --jobs at a time. --model only writes a calibrated copy of the
MuJoCo model next to it; it does not change the values.

Locked-set score (mean mrad RMS over the six logs), 2026-12-22, ActuatorID main, mujoco 3.10, Julia 1.13:

| Values | All joints | elbow_flex |
|---|---|---|
| no actuator model | 81.03 | 96.18 |
| manual/leader.toml (previous library:sts3215-leader, fitted on manual/leader_logs only) | 20.02 | 46.42 |
| all data (leader_all_data.toml, the library entry now) | 17.56 | 39.21 |
| 70% subsets, seeds 1 to 5 | 17.51, 18.00, 17.19, 16.65, 17.09 | 35.4 to 41.5 |

Rerun with this script on Julia 1.11 (same logs, same subsets): all data 17.55 (elbow_flex 39.19),
subsets 17.64, 18.26, 17.48, 17.11, 16.96, manual/leader.toml 20.02, no model 81.03.

The same procedure on the follower scored 5.04 against 4.62 for manual/follower.toml, so the
follower entry stays the single-session fit.
"""
import argparse
import os
import random
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

L = Path(__file__).parent / "logs_2026_12_15"
NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
# All leader logs of the day but more/leader_heldout_b, in the order the fit was run with (it sets the subsets).
TRAIN = """chirp/leader_chirp.csv
manual/leader_heldout_warm/high_random8.csv manual/leader_heldout_warm/mid_random7.csv manual/leader_heldout_warm/side_random9.csv
manual/leader_heldout/high_random5.csv manual/leader_heldout/mid_random4.csv manual/leader_heldout/side_random6.csv
manual/leader_logs/high_random1.csv manual/leader_logs/high_small.csv manual/leader_logs/high_steps.csv
manual/leader_logs/mid_random1.csv manual/leader_logs/mid_random2.csv manual/leader_logs/mid_small.csv manual/leader_logs/mid_steps.csv
manual/leader_logs/side_random1.csv manual/leader_logs/side_small.csv manual/leader_logs/side_steps.csv
more/leader_chirp_2.csv
more/leader_heldout_a/high_random21.csv more/leader_heldout_a/high_random24.csv more/leader_heldout_a/mid_random20.csv
more/leader_heldout_a/mid_random23.csv more/leader_heldout_a/side_random22.csv more/leader_heldout_a/side_random25.csv
more/leader_multisine_2.csv multisine/leader_multisine.csv""".split()
LOCKED = sorted((L / "more" / "leader_heldout_b").glob("*random*.csv"))
FIRST = L / "more" / "leader_heldout_b" / "mid_random30.csv"


def subset(seed, logs=TRAIN):
    random.seed(seed)
    return sorted(random.sample(logs, max(3, int(0.7 * len(logs)))))


def fit(out, logs, model=None):
    env = {**os.environ, "PYTHON_JULIACALL_THREADS": "1", "JULIA_NUM_THREADS": "1", "OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1"}
    cmd = [sys.executable, "-m", "actuatorid.calibrate", "--out", str(out), *(["--model", model] if model else []),
           *[str(L / p) for p in logs], str(FIRST)]
    with open(f"{out}_fit.log", "w") as log:
        subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, env=env, check=True)
    return f"{out}.toml"


def score(values, logs=LOCKED):
    """Mean over the logs of the mrad RMS per log (all joints and per joint); values None is the no-model baseline."""
    import actuatorid
    from actuatorid.calibrate import HERE, read_logs
    from actuatorid.sim import acceleration_limits, load_values
    rms = lambda e: 1000 * float(np.sqrt(np.mean(e ** 2)))  # noqa: E731
    if values is not None:
        joints = [load_values(str(values))[n] for n in NAMES]
        ramp = acceleration_limits(str(values))
    rows = []
    for log in read_logs([str(p) for p in logs], NAMES):
        pred = log["commands"] if values is None else actuatorid.simulate_arm(HERE / "so101.toml", joints, log["t"], log["commands"], log["angles"][0], acceleration=ramp)
        err = pred - log["angles"]
        rows.append([rms(err)] + [rms(err[:, i]) for i in range(len(NAMES))])
    return np.mean(rows, axis=0)


def report(label, mean):
    print(f"| {label} | " + " | ".join(f"{v:.2f}" for v in mean) + " |", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--out", help="folder for the fits")
    parser.add_argument("--subsets", action="store_true", help="also fit the 5 seeded 70%% subsets")
    parser.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2), help="fits at a time (default: half the cores)")
    parser.add_argument("--model", default=None, help="MuJoCo model for the all-data fit, as the job ran it (does not change the values)")
    parser.add_argument("--score", nargs="+", metavar="VALUES", help="only score these values files on the locked set")
    args = parser.parse_args()
    missing = [p for p in TRAIN if not (L / p).exists()]
    assert not missing and len(TRAIN) == 26 and len(LOCKED) == 6, missing
    assert not set(TRAIN) & {str(p.relative_to(L)) for p in LOCKED}
    print("| Values | All joints | " + " | ".join(NAMES) + " |\n|---|---|" + "---|" * len(NAMES))
    if args.score:
        for values in args.score:
            report(values, score(values))
        raise SystemExit
    if not args.out:
        parser.error("--out or --score is needed")
    os.makedirs(args.out, exist_ok=True)
    runs = [("all data", Path(args.out) / "leader_all", TRAIN, args.model)]
    if args.subsets:
        runs += [(f"70% subset seed {s}", Path(args.out) / f"leader_sub{s}", subset(s), None) for s in range(1, 6)]
    with ThreadPoolExecutor(args.jobs) as pool:
        files = list(pool.map(lambda r: fit(*r[1:]), runs))
    report("no actuator model", score(None))
    report("manual/leader.toml", score(L / "manual" / "leader.toml"))
    for (label, *_), values in zip(runs, files):
        report(label, score(values))
