"""Build library/koch-community.toml from public Koch LeRobot datasets, and score it on arms it was not made from.

    cd python && python ../benchmark/koch_library.py --model path/to/mujoco_menagerie/low_cost_robot_arm/low_cost_robot_arm.xml \\
        --fits DIR --report ../benchmark/results/koch-community.md           # add --write to write the toml

The Koch sibling of benchmark/community_library.py. Datasets are found and checked as benchmark/public_arms_dynamixel.py
does it (LeRobot before 0.2, mapped to the Menagerie model's zeros, one per Hub user, a license in LICENSES), and a
dataset whose held-out episode has the same commands as one already taken is left out (the same data uploaded twice).
Each is fitted with `actuatorid-calibrate --hf-dataset REPO --servos dynamixel --units degrees --calibration old
--episodes 0 1 2 3 --ranges-k 0 --start actuatorid/koch_start.toml` (episodes 0 to 2 fitted, 3 held out, the neutral
start, so no prior toward the community values).

Episode 3 of every arm is then scored, mrad RMS over the six joints and over the five arm joints:

    none     the command as the angle
    stock    the --model file replayed in MuJoCo, its joint limits off (as in public_arms_dynamixel.py)
    loo      per joint and value, the median of the other arms' fits (leave-one-out): the entry, without this arm
    split    the median of the fits of the other half of the arms (halves: every second arm in Hub order)
    own      the arm's own fit (same arm and session: a bound, not a fair test)

An arm whose own fit misses by more than community_library.SANE times the median of the others is left out of the
medians, as for the SO-101 entry. The entry is the median of all arms kept; its heldout_mrad is the loo median.
"""

import argparse
import hashlib
import json
import os
import statistics
import subprocess
import sys
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from datetime import date
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import community_library as community  # noqa: E402
import public_arms_dynamixel as koch  # noqa: E402
from public_arms import TEST, one_per_user, outside, rms  # noqa: E402

PYTHON = community.PYTHON
KEYS = ["none", "stock", "loo", "split", "own"]
FLAGS = koch.FLAGS + ["--episodes", *map(str, community.EPISODES), "--ranges-k", "0",
                       "--start", "actuatorid/koch_start.toml"]  # the plain fit: a neutral start, no prior toward the community values
ENTRY = PYTHON / "actuatorid" / "library" / "koch-community.toml"


def fit(repo, fits, timeout):
    """The fitted values file of `repo` in `fits`, fitted first if it is not there."""
    out = fits / repo.replace("/", "__")
    if not Path(f"{out}.toml").is_file():
        cmd = [sys.executable, "-m", "actuatorid.calibrate", "--hf-dataset", repo, *FLAGS, "--out", str(out)]
        try:
            done = subprocess.run(cmd, capture_output=True, text=True, cwd=PYTHON, timeout=timeout)
        except subprocess.TimeoutExpired:
            raise RuntimeError(f"{repo}: fit over {timeout} s")
        Path(f"{out}.log").write_text(done.stdout + done.stderr)
        if done.returncode:
            raise RuntimeError(f"{repo}: {done.stderr.strip().splitlines()[-1:]}")
    return Path(f"{out}.toml")


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--model", type=Path, required=True, help="stock MuJoCo model: Menagerie's low_cost_robot_arm.xml")
    parser.add_argument("--fits", type=Path, required=True, help="folder of the per-dataset fits (made if missing, reused)")
    parser.add_argument("--arms", type=int, default=40, help="how many arms to use")
    parser.add_argument("--scan", type=int, default=1000, help="how many of the most downloaded Hub matches to look at")
    parser.add_argument("--jobs", type=int, default=2, help="fits at a time")
    parser.add_argument("--fit-timeout", type=float, default=1800, help="seconds per fit")
    parser.add_argument("--write", action="store_true", help="write the library entry")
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
    limited[-1] = False
    free = mujoco.MjModel.from_xml_path(str(args.model))
    free.jnt_limited[:] = 0

    saved = args.fits / "found.json"  # the Hub search, kept so a rerun scores the same arms
    if saved.is_file():
        found, skipped = json.loads(saved.read_text())
        skipped = Counter(skipped)
    else:
        found, skipped = koch.discover(args.scan)
        saved.write_text(json.dumps([found, skipped]))
    licenses = dict(found)
    unique = one_per_user([r for r, _ in found])
    skipped["another dataset of the same Hub user"] += len(found) - len(unique)

    def check(repo):
        try:
            test = to_model(hub_logs(repo, names, "degrees", None, [TEST]), names)[0]
        except Exception as problem:
            return repo, None, f"test episode unreadable ({type(problem).__name__}: {str(problem)[:80]})"
        away = koch.far(test["angles"], low, high, limited, names)
        test["strict"] = not outside(test["angles"], low, high, limited, names)
        return repo, test, f"over {koch.WIDE} rad past the model's joint ranges ({', '.join(away)})" if away else None

    tests, order, seen, checked = {}, [], {}, 0
    with ThreadPoolExecutor(1) as pool:  # one at a time: the download progress line is not thread safe
        for start in range(0, len(unique), 4):
            if len(order) >= args.arms:
                break
            for repo, test, why in pool.map(check, unique[start:start + 4]):
                checked += 1
                if why:
                    skipped[why.split(" (")[0]] += 1
                    print(f"skipped {repo}: {why}", flush=True)
                    continue
                key = hashlib.sha1(np.round(np.asarray(test["commands"]), 6).tobytes()).hexdigest()
                if key in seen:
                    skipped["same data as another dataset"] += 1
                    print(f"skipped {repo}: same held-out episode as {seen[key]}", flush=True)
                elif len(order) < args.arms:
                    seen[key] = repo
                    tests[repo] = test
                    order.append(repo)
    print(f"{len(order)} arms of {checked} checked", flush=True)

    failed = {}

    def tryfit(repo):
        try:
            return repo, fit(repo, args.fits, args.fit_timeout)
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
    fitted = {repo: load_values(files[repo]) for repo in order}

    def simulate(values, test):
        return actuatorid.simulate_arm(arm, [values[n] for n in names], test["t"], test["commands"], test["angles"][0],
                                       acceleration=community.ramp(values, names))

    own = {r: rms(simulate(fitted[r], tests[r]), tests[r]["angles"]) for r in order}
    rejected = community.sane(own)
    for repo, why in rejected.items():
        print(f"left out of the medians {repo}: {why}")
    build = [r for r in order if r not in rejected]
    half = {r: i % 2 for i, r in enumerate(order)}
    halves = [community.median([fitted[r] for r in build if half[r] == h], names) for h in (0, 1)]

    rows = []
    for repo in order:
        test = tests[repo]
        others = community.median([fitted[r] for r in build if r != repo], names)
        predictions = {"none": test["commands"], "stock": replay(free, names, test["t"], test["commands"], test["angles"][0]),
                       "loo": simulate(others, test), "split": simulate(halves[1 - half[repo]], test),
                       "own": simulate(fitted[repo], test)}
        rows.append({"id": repo, "license": licenses[repo], "strict": test["strict"], "build": repo in build,
                     "all": {k: rms(p, test["angles"]) for k, p in predictions.items()},
                     "arm": {k: rms(p, test["angles"], slice(0, 5)) for k, p in predictions.items()}})
        print(json.dumps(rows[-1]), flush=True)

    entry = community.median([fitted[r] for r in build], names)
    loo = statistics.median(r["all"]["loo"] for r in rows)
    out = [f"# Koch community entry: library:koch-community ({date.today()})", "",
           f"Per joint and value, the median of plain fits of {len(build)} public Koch v1.1 LeRobot datasets (Dynamixel "
           f"XL430/XL330), one per Hub user, recorded with LeRobot before 0.2 and mapped to the Menagerie model's zeros. "
           f"Held-out error, mrad RMS, on episode {TEST} of each dataset (episodes 0 to 2 fitted), scored with values that "
           "never saw that dataset: loo is the median of the other arms' fits, split the median of the other half's fits. "
           f"Stock: {args.model.name} (MuJoCo Menagerie) in MuJoCo {mujoco.__version__}, joint limits off. Own: the arm's own "
           "fit (same session, a bound). Script: benchmark/koch_library.py.", "",
           f"Checked {checked} datasets with a permissive license. Left out: " +
           ", ".join(f"{n} {why}" for why, n in skipped.most_common()) + "."]
    if rejected:
        out += [""] + [f"- scored, not in the medians: {r} ({why})" for r, why in rejected.items()]
    out += [""]
    for part, title in (("all", "All six joints"), ("arm", "Arm joints, no gripper")):
        med = {k: statistics.median(r[part][k] for r in rows) for k in KEYS}
        better = lambda a, b: sum(r[part][a] < r[part][b] for r in rows)
        out += [f"## {title}", "", "| Dataset | No model | Stock | loo | split | Own fit |", "|---|---|---|---|---|---|"]
        out += [f"| {r['id']}{'' if r['build'] else ' (not in the medians)'} | " +
                " | ".join(f"{r[part][k]:.1f}" for k in KEYS) + " |" for r in rows]
        out += [f"| median ({len(rows)}) | " + " | ".join(f"{med[k]:.1f}" for k in KEYS) + " |", ""]
        out += [f"- loo beats stock on {better('loo', 'stock')} of {len(rows)}, no model on {better('loo', 'none')}",
                f"- split beats stock on {better('split', 'stock')} of {len(rows)}, no model on {better('split', 'none')}",
                f"- own fit beats loo on {better('own', 'loo')} of {len(rows)}", ""]
    out += ["## Command", "", "```sh", "git clone --depth 1 https://github.com/google-deepmind/mujoco_menagerie", "cd python",
            f"python ../benchmark/koch_library.py --model path/to/mujoco_menagerie/low_cost_robot_arm/{args.model.name} "
            f"--fits fits --arms {args.arms} --scan {args.scan} --write --report ../benchmark/results/koch-community.md", "```", ""]
    print("\n" + "\n".join(out))
    for n in names:
        print(n, {k: round(v, 4) for k, v in entry[n].items()})
    if args.report:
        args.report.write_text("\n".join(out))
    if args.write:
        write(entry, names, build, licenses, loo)


def write(values, names, build, licenses, loo):
    lines = ["# Per joint and value, the median of `actuatorid-calibrate --hf-dataset --servos dynamixel` fits of public Koch",
             f"# v1.1 LeRobot datasets, all {'/'.join(sorted({licenses[r] for r in build}))} on the Hub. Made by benchmark/koch_library.py;",
             "# read with \"library:koch-community\" wherever a values file is taken, with --arm koch (koch.toml joint names).",
             "# A start for a Koch nobody measured, not a fit of it: 30 fps LeRobot before 0.2 data.",
             "[metadata]", 'servo = "dynamixel xl430/xl330"', 'role = "follower"',
             'arm = "Koch v1.1, public LeRobot datasets"',
             'method = "median per joint and value of per-dataset fits (episodes 0 to 2 fitted, 3 held out); acceleration: '
             'the most common limit among the arms that chose one; LeRobot before 0.2 calibration mapped to the model zeros"',
             'data = "30 fps teleoperation and some policy rollouts (eval_ datasets), with contact"',
             f'date = "{date.today()}"', "source = [" + ", ".join(f'"{r}"' for r in build) + "]",
             "licenses = [" + ", ".join(sorted({f'"{licenses[r]}"' for r in build})) + "]",
             f"n_arms = {len(build)}",
             f"heldout_mrad = {loo:.1f}  # median over the arms of their episode 3, scored with the median of the other arms"]
    for n in names:
        lines += ["", "[[joint]]", f'name = "{n}"'] + [f"{k} = {v:.10g}" for k, v in values[n].items()]
    ENTRY.write_text("\n".join(lines) + "\n")
    print("wrote", ENTRY)


if __name__ == "__main__":
    main()
