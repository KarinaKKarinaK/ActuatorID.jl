"""Held-out error on other people's Koch arms (Dynamixel): no model, the stock MuJoCo model, the other arms, own fit.

    cd python && python ../benchmark/public_arms_dynamixel.py --model path/to/mujoco_menagerie/low_cost_robot_arm/low_cost_robot_arm.xml \\
        --fits DIR --report ../benchmark/results/public_arms_dynamixel.md

The Koch sibling of benchmark/public_arms.py. Model: MuJoCo Menagerie's low_cost_robot_arm.xml (Alexander Koch's arm,
Apache-2.0), the only Koch MuJoCo model known; koch.toml has its links. Datasets: LeRobot datasets on the Hub found
by searching "koch", most downloaded first, kept with robot_type koch or koch_follower, a license in LICENSES, not
simulated, fps 30 or more, 4 episodes or more, and LeRobot before 0.2's main_ joint names: those stored degrees, in
a calibration actuatorid.convention maps to the model's zeros (KOCH_OLD). LeRobot 0.2's Koch datasets are left out:
their zero is the middle of each arm's own recorded range, which has no known place in the model, and most are
normalized with that range unknown. One dataset per Hub user. The first --arms that pass are used.

Joint ranges: the model's pitch and elbow ranges are narrower than LeRobot's Koch reaches (most logs rest about 7 deg
past them, the arm leaning back and the forearm folded), so public_arms.py's rule (over 5% of the samples more than
0.05 rad past a range) would leave out almost every arm, and the stock model replayed as it is would be held at its
limits. Here the zero check is the same rule with WIDE rad instead of 0.05: wide enough for those rests, far too
narrow for a wrong zero (90 deg off) or a wrong sign. The stock model is replayed with its joint limits off (its
actuators as they are), as koch.toml's own fits have none. How many arms pass the 0.05 rad rule is reported.

Each arm is fitted with `actuatorid-calibrate --hf-dataset REPO --servos dynamixel --units degrees --calibration old
--episodes 0 1 2 3 --ranges-k 0` (episodes 0 to 2 fitted, 3 held out), --jobs at a time. Episode 3 is then scored,
mrad RMS, over all six joints and over the five arm joints (no gripper):

    none        the command as the angle (a perfect position servo)
    stock       the --model file replayed in MuJoCo as it is (actuatorid.sim.replay)
    others      per joint and value, the median of the other arms' fits (leave-one-out, as the community entry of
                the SO-101 is made): what a Koch owner gets without fitting their own arm
    own         the arm's own fit (same arm and session: a bound, not a fair test)

Needs pip install 'actuatorid[lerobot,mujoco]'.
"""

import argparse
import json
import os
import statistics
import sys
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from datetime import date
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import community_library as community  # noqa: E402
from public_arms import LICENSES, SHARE, TEST, one_per_user, outside, rms  # noqa: E402

PYTHON = community.PYTHON
KEYS = ["none", "stock", "others", "own"]
FLAGS = community.DEGREES + ["--servos", "dynamixel", "--calibration", "old"]
KOCH = {"koch", "koch_follower"}
WIDE = 0.25  # rad past a range allowed for SHARE of the samples: the zero check, see above


def far(angles, low, high, limited, names, margin=WIDE):
    """Names of the joints that spend over SHARE of `angles` more than `margin` past [low, high]."""
    import numpy as np

    angles = np.asarray(angles)
    out = ((angles < np.asarray(low) - margin) | (angles > np.asarray(high) + margin)).mean(0)
    return [n for n, lim, share in zip(names, limited, out) if lim and share > SHARE]


def summary(rows, part):
    med = {k: statistics.median(r[part][k] for r in rows) for k in KEYS}
    n = len(rows)
    better = lambda a, b: sum(r[part][a] < r[part][b] for r in rows)
    return med, [f"stock beats no model on {better('stock', 'none')} of {n}",
                 f"others beat stock on {better('others', 'stock')} of {n}",
                 f"own fit beats stock on {better('own', 'stock')} of {n}",
                 f"own fit beats no model on {better('own', 'none')} of {n}",
                 f"own fit beats others on {better('own', 'others')} of {n}"]


def discover(scan):
    """[(repo, license)] of Hub LeRobot datasets matching "koch" that can join, most downloaded first, and Counter of
    the skip reasons; looks at the `scan` most downloaded matches."""
    from huggingface_hub import HfApi, hf_hub_download

    found, skipped = [], Counter()
    for d in HfApi().list_datasets(search="koch", filter="LeRobot", sort="downloads", limit=scan, full=True):
        tags = d.tags or []
        license = next((t.split(":", 1)[1] for t in tags if t.startswith("license:")), None)
        if license not in LICENSES:
            skipped[f"license {license}"] += 1
            continue
        if community.SIMULATED.search(d.id) or any(t.lower() in ("sim", "simulation", "simulated") for t in tags):
            skipped["simulated"] += 1
            continue
        try:
            info = json.loads(Path(hf_hub_download(d.id, "meta/info.json", repo_type="dataset")).read_text())
        except Exception:
            skipped["no meta/info.json"] += 1
            continue
        names = info.get("features", {}).get("action", {}).get("names")
        if isinstance(names, dict):
            names = next(iter(names.values()), None)
        names = [str(n) for n in names or []]
        if str(info.get("robot_type")) not in KOCH:
            skipped["robot_type not koch"] += 1
        elif names != [f"main_{n}" for n in community.NAMES]:
            skipped["LeRobot 0.2 calibration (no place in the model)" if names and names[0].endswith(".pos") else "joints"] += 1
        elif (info.get("fps") or 0) < 30:
            skipped[f"fps {info.get('fps')}"] += 1
        elif (info.get("total_episodes") or 0) < len(community.EPISODES):
            skipped["fewer than 4 episodes"] += 1
        else:
            found.append((d.id, license))
    return found, skipped


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--model", type=Path, required=True, help="stock MuJoCo model: Menagerie's low_cost_robot_arm.xml")
    parser.add_argument("--fits", type=Path, required=True, help="folder of the per-dataset fits (made if missing, reused)")
    parser.add_argument("--arms", type=int, default=40, help="how many arms to score")
    parser.add_argument("--scan", type=int, default=1000, help="how many of the most downloaded Hub matches to look at")
    parser.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2), help="fits at a time (default: half the cores)")
    parser.add_argument("--fit-timeout", type=float, default=1800, help="seconds per fit")
    parser.add_argument("--report", type=Path, help="write the result as markdown here")
    args = parser.parse_args()
    args.fits.mkdir(parents=True, exist_ok=True)

    import mujoco

    import actuatorid
    from actuatorid.convention import KOCH as names
    from actuatorid.convention import to_model
    from actuatorid.hub import logs as hub_logs
    from actuatorid.sim import load_values, replay

    model = mujoco.MjModel.from_xml_path(str(args.model))
    ids = [model.joint(n).id for n in names]
    low, high = model.jnt_range[ids].T
    limited = model.jnt_limited[ids].astype(bool)
    limited[-1] = False  # the gripper's scale and zero differ between arms, as in convention.RANGES
    free = mujoco.MjModel.from_xml_path(str(args.model))
    free.jnt_limited[:] = 0  # the stock model's actuators, without its joint limits (see above)

    found, skipped = discover(args.scan)
    licenses = dict(found)
    unique = one_per_user([r for r, _ in found])
    skipped["another dataset of the same Hub user"] += len(found) - len(unique)

    def check(repo):
        try:
            test = to_model(hub_logs(repo, names, "degrees", None, [TEST]), names)[0]
        except Exception as problem:  # a missing episode file, a schema the reader does not know
            return repo, None, f"test episode unreadable ({type(problem).__name__}: {str(problem)[:80]})"
        away = far(test["angles"], low, high, limited, names)
        test["strict"] = not outside(test["angles"], low, high, limited, names)
        return repo, test, f"zero not the model's: over {WIDE} rad past the joint ranges ({', '.join(away)})" if away else None

    tests, order, checked = {}, [], 0
    with ThreadPoolExecutor(4) as pool:
        for start in range(0, len(unique), 4):
            if len(order) >= args.arms:
                break
            for repo, test, why in pool.map(check, unique[start:start + 4]):
                checked += 1
                if why:
                    skipped[f"over {WIDE} rad past the model's joint ranges" if why.startswith("zero") else "test episode unreadable"] += 1
                    print(f"skipped {repo}: {why}", flush=True)
                elif len(order) < args.arms:
                    tests[repo] = test
                    order.append(repo)
    print(f"{len(order)} arms in range of {checked} checked", flush=True)

    failed = {}

    def tryfit(repo):
        try:
            return repo, community.fit(repo, FLAGS, args.fits, args.fit_timeout)
        except RuntimeError as problem:
            failed[repo] = str(problem).split(": ", 1)[-1][:160]
            return repo, None
    with ThreadPoolExecutor(args.jobs) as pool:
        files = {repo: path for repo, path in pool.map(tryfit, order) if path}
    for repo, why in failed.items():
        print(f"fit failed {repo}: {why}")
        skipped["fit failed"] += 1
    order = [r for r in order if r in files]

    arm = PYTHON / "actuatorid" / "koch.toml"
    fitted = {repo: load_values(path) for repo, path in files.items()}

    def simulate(values, test):
        return actuatorid.simulate_arm(arm, [values[n] for n in names], test["t"], test["commands"], test["angles"][0],
                                       acceleration=community.ramp(values, names))

    rows = []
    for repo in order:
        test = tests[repo]
        others = community.median([fitted[r] for r in order if r != repo], names)
        predictions = {"none": test["commands"], "stock": replay(free, names, test["t"], test["commands"], test["angles"][0]),
                       "others": simulate(others, test), "own": simulate(fitted[repo], test)}
        rows.append({"id": repo, "license": licenses[repo], "strict": test["strict"],
                     "all": {k: rms(p, test["angles"]) for k, p in predictions.items()},
                     "arm": {k: rms(p, test["angles"], slice(0, 5)) for k, p in predictions.items()}})
        print(json.dumps(rows[-1]), flush=True)

    out = [f"# Public Koch arms (Dynamixel): stock model, other arms, own fit ({date.today()})", "",
           f"Held-out error, mrad RMS, on episode {TEST} of each dataset (episodes 0 to 2 fitted), {len(rows)} arms, one per "
           f"Hub user, all recorded with LeRobot before 0.2 and mapped to the model's zeros (actuatorid.convention.KOCH_OLD). "
           f"Stock: {args.model.name} (MuJoCo Menagerie, Alexander Koch's arm; LeRobot's Koch v1.1 differs a little in its "
           f"parts) replayed in MuJoCo {mujoco.__version__} with its joint limits off (narrower than LeRobot's Koch reaches; "
           f"{sum(r['strict'] for r in rows)} of the {len(rows)} held-out episodes stay within 0.05 rad of them, public_arms.py's "
           f"rule, marked in). Others: per joint and value, the median of the other arms' fits "
           "(leave-one-out). Own: the arm's own fit (same session, a bound).", "",
           f"Checked {checked} datasets with a permissive license, one per Hub user. Left out: " +
           ", ".join(f"{n} {why}" for why, n in skipped.most_common()) + ".", ""]
    for part, title in (("all", "All six joints"), ("arm", "Arm joints, no gripper")):
        med, wins = summary(rows, part)
        out += [f"## {title}", "", "| Dataset | License | No model | Stock | Others | Own fit |", "|---|---|---|---|---|---|"]
        out += [f"| {r['id']}{' (in)' if r['strict'] else ''} | {r['license']} | " + " | ".join(f"{r[part][k]:.1f}" for k in KEYS) + " |" for r in rows]
        out += [f"| median ({len(rows)}) | | " + " | ".join(f"{med[k]:.1f}" for k in KEYS) + " |", ""]
        out += [f"- {w}" for w in wins]
        inside = [r for r in rows if r["strict"]]
        if inside:
            m, w = summary(inside, part)
            out += [f"- inside the model's ranges ({len(inside)} arms): median " + ", ".join(f"{k} {m[k]:.1f}" for k in KEYS) + "; " + "; ".join(w)]
        out += [""]
    out += ["## Command", "", "```sh", "git clone --depth 1 https://github.com/google-deepmind/mujoco_menagerie", "cd python",
            f"python ../benchmark/public_arms_dynamixel.py --model path/to/mujoco_menagerie/low_cost_robot_arm/{args.model.name} "
            f"--fits fits --arms {args.arms} --scan {args.scan} --report ../benchmark/results/public_arms_dynamixel.md", "```", ""]
    print("\n" + "\n".join(out))
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text("\n".join(out))


if __name__ == "__main__":
    main()
