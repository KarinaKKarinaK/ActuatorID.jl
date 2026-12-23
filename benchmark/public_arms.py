"""Held-out error on other people's SO-100/SO-101 arms: no model, the stock MuJoCo model, the community entry, own fit.

    cd python && python ../benchmark/public_arms.py --model path/to/SO-ARM100/Simulation/SO101/so101_new_calib.xml \\
        --fits DIR --report ../benchmark/results/public_arms.md

Datasets: the degrees, old and new ones of benchmark/community_datasets.txt, then community_library.discover() (most
downloaded LeRobot datasets that pass community_library.judge: SO-100/SO-101, six joints, fps 30 or more, 4
episodes or more, units proven from the data). Kept only with a license in LICENSES, one dataset per Hub user
(so N counts arms, not tasks), and only if the held-out episode stays inside the stock model's joint ranges, by
the rule `actuatorid-calibrate --compare model.xml` notes: a joint more than 5% of the samples over 0.05 rad past
its range means the log's zero is not the model's, and the stock column would not be fair. Datasets recorded with
LeRobot before 0.2 (old calibration: arm stretched out = 0) are mapped to the model's zeros when
actuatorid.convention.detect says so from the episode (main_ joint names, outside the ranges as stored, inside once
mapped), fitted with --calibration old and marked "old" in the table; the others are fitted with --calibration new.
Skipped datasets are counted with the reason. The first --arms that pass are used.

Each arm is fitted as community_library.fit does it (`actuatorid-calibrate --hf-dataset REPO --units degrees
--episodes 0 1 2 3 --ranges-k 0`: episodes 0 to 2 fitted, 3 held out; fits already in DIR are reused), --jobs at a
time. Episode 3 is then scored, mrad RMS, over all six joints and over the five arm joints (no gripper):

    none        the command as the angle (a perfect position servo)
    stock       the --model file replayed in MuJoCo as it is (actuatorid.sim.replay)
    community   library:sts3215-community; for an arm in its source list, the median of the other source arms'
                fits instead (community_library.median, leave-one-out), marked "loo", so no arm scores itself
    own         the arm's own fit (same arm and session: a bound, not a fair test)

Needs pip install 'actuatorid[lerobot,mujoco]'.
"""

import argparse
import json
import os
import statistics
import sys
import tomllib
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from datetime import date
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import community_library as community  # noqa: E402

PYTHON = community.PYTHON
LICENSES = {"apache-2.0", "mit", "cc0-1.0", "cc-by-4.0"}
TEST = community.EPISODES[-1]
KEYS = ["none", "stock", "community", "own"]
MARGIN, SHARE = 0.05, 0.05  # rad past the range, share of samples: the rule of actuatorid-calibrate --compare model.xml


def outside(angles, low, high, limited, names):
    """Names of the joints that spend over SHARE of `angles` (samples x joints, rad) more than MARGIN past [low, high]."""
    angles = np.asarray(angles)
    out = ((angles < np.asarray(low) - MARGIN) | (angles > np.asarray(high) + MARGIN)).mean(0)
    return [n for n, lim, share in zip(names, limited, out) if lim and share > SHARE]


def rms(prediction, angles, columns=slice(None)):
    return 1000 * float(np.sqrt(np.mean((np.asarray(prediction)[:, columns] - np.asarray(angles)[:, columns]) ** 2)))


def summary(rows, part):
    """Median of each column of `rows` (dicts with {part: {key: mrad}}) and the per-arm wins, as lines."""
    med = {k: statistics.median(r[part][k] for r in rows) for k in KEYS}
    n = len(rows)
    better = lambda a, b: sum(r[part][a] < r[part][b] for r in rows)
    wins = [f"stock beats no model on {better('stock', 'none')} of {n}",
            f"community beats stock on {better('community', 'stock')} of {n}",
            f"own fit beats stock on {better('own', 'stock')} of {n}",
            f"own fit beats community on {better('own', 'community')} of {n}"]
    return med, wins


def one_per_user(repos):
    seen, out = set(), []
    for repo in repos:
        user = repo.split("/")[0].lower()
        if user not in seen:
            seen.add(user)
            out.append(repo)
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--model", type=Path, required=True, help="stock MuJoCo model, such as SO-ARM100's so101_new_calib.xml")
    parser.add_argument("--fits", type=Path, required=True, help="folder of the per-dataset fits (made if missing, reused)")
    parser.add_argument("--arms", type=int, default=20, help="how many arms to score")
    parser.add_argument("--scan", type=int, default=300, help="how many of the most downloaded Hub matches discover() checks")
    parser.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2), help="fits at a time (default: half the cores)")
    parser.add_argument("--fit-timeout", type=float, default=1200, help="seconds per fit")
    parser.add_argument("--report", type=Path, help="write the result as markdown here")
    args = parser.parse_args()
    args.fits.mkdir(parents=True, exist_ok=True)

    import mujoco

    import actuatorid
    from actuatorid.convention import detect, to_model
    from actuatorid.hub import download
    from actuatorid.hub import logs as hub_logs
    from actuatorid.sim import load_values, replay

    names = community.NAMES
    model = mujoco.MjModel.from_xml_path(str(args.model))
    ids = [model.joint(n).id for n in names]
    low, high = model.jnt_range[ids].T
    limited = model.jnt_limited[ids].astype(bool)

    saved = args.fits / "licenses.json"
    licenses = json.loads(saved.read_text()) if saved.is_file() else {}
    listed = [r for r, kind in community.read_list().items() if kind in ("degrees", "old", "new")]
    for repo in listed:
        if repo not in licenses:
            licenses[repo] = community.license_of(repo)
    found, _ = community.discover(set(community.read_list()), args.scan)
    for repo, license, _ in found:
        licenses[repo] = license
    saved.write_text(json.dumps(licenses, indent=1))

    skipped = Counter()
    candidates = []
    for repo in listed + [r for r, _, _ in found]:
        if licenses.get(repo) not in LICENSES:
            skipped[f"license {licenses.get(repo)}"] += 1
        else:
            candidates.append(repo)
    unique = one_per_user(candidates)
    skipped["another dataset of the same Hub user"] += len(candidates) - len(unique)

    def check(repo):
        try:
            test = hub_logs(repo, names, "degrees", None, [TEST])[0]
            info = json.loads((download(repo, ["meta/*", "meta/**"]) / "meta" / "info.json").read_text())
        except Exception as problem:  # a missing episode file, a schema the reader does not know
            return repo, None, f"test episode unreadable ({type(problem).__name__})"
        found, _ = detect(info, [test], names)
        if found == "old":
            test = to_model([test], names)[0]
        test["calibration"] = "old" if found == "old" else "new"
        away = outside(test["angles"], low, high, limited, names)
        return repo, test, (f"outside the model's joint ranges ({', '.join(away)}" + (", calibration unclear)" if found is None else ")")
                            if away else None)

    tests, order, checked = {}, [], 0
    with ThreadPoolExecutor(8) as pool:
        for start in range(0, len(unique), 8):
            if len(order) >= args.arms:
                break
            for repo, test, why in pool.map(check, unique[start:start + 8]):
                checked += 1
                if why:
                    skipped["outside the model's joint ranges" if why.startswith("outside") else why] += 1
                    print(f"skipped {repo}: {why}", flush=True)
                elif len(order) < args.arms:
                    tests[repo] = test
                    order.append(repo)
    print(f"{len(order)} arms in range of {checked} checked, {sum(tests[r]['calibration'] == 'old' for r in order)} of them "
          "mapped from the old calibration", flush=True)

    source = tomllib.loads((PYTHON / "actuatorid" / "library" / "sts3215-community.toml").read_text())["metadata"]["source"]
    failed = {}

    def tryfit(repo):
        try:
            flags = community.DEGREES + ["--calibration", tests[repo]["calibration"] if repo in tests else "new"]
            return repo, community.fit(repo, flags, args.fits, args.fit_timeout)
        except RuntimeError as problem:
            failed[repo] = str(problem).split(": ", 1)[-1][:160]
            return repo, None
    with ThreadPoolExecutor(args.jobs) as pool:
        files = {repo: path for repo, path in pool.map(tryfit, list(dict.fromkeys(order + source))) if path}
    for repo, why in failed.items():
        print(f"fit failed {repo}: {why}")
        if repo in order:
            skipped["fit failed"] += 1
    order = [r for r in order if r in files]

    arm = PYTHON / "actuatorid" / "so101.toml"
    fitted = {repo: load_values(path) for repo, path in files.items()}
    shipped = load_values("library:sts3215-community")

    def simulate(values, test):
        return actuatorid.simulate_arm(arm, [values[n] for n in names], test["t"], test["commands"], test["angles"][0],
                                       acceleration=community.ramp(values, names))

    rows = []
    for repo in order:
        test = tests[repo]
        loo = repo in source
        entry = community.median([fitted[r] for r in source if r != repo and r in fitted], names) if loo else shipped
        predictions = {"none": test["commands"], "stock": replay(model, names, test["t"], test["commands"], test["angles"][0]),
                       "community": simulate(entry, test), "own": simulate(fitted[repo], test)}
        rows.append({"id": repo, "license": licenses[repo], "loo": loo, "old": test["calibration"] == "old",
                     "all": {k: rms(p, test["angles"]) for k, p in predictions.items()},
                     "arm": {k: rms(p, test["angles"], slice(0, 5)) for k, p in predictions.items()}})
        print(json.dumps(rows[-1]), flush=True)

    out = [f"# Public SO-100/SO-101 arms: stock model, community entry, own fit ({date.today()})", "",
           f"Held-out error, mrad RMS, on episode {TEST} of each dataset (episodes 0 to 2 fitted), {len(rows)} arms, one per "
           f"Hub user. Stock: {args.model.name} replayed in MuJoCo {mujoco.__version__}. Community: library:sts3215-community; "
           "rows marked loo are arms in its source list, scored with the median of the other source arms' fits. Rows marked old "
           f"({sum(r['old'] for r in rows)} arms) were recorded with LeRobot before 0.2's calibration and are mapped to the model's "
           "zeros (actuatorid.convention).", "",
           f"Checked {checked} datasets with a permissive license, one per Hub user. Left out: " +
           ", ".join(f"{n} {why}" for why, n in skipped.most_common()) + ".", ""]
    for part, title in (("all", "All six joints"), ("arm", "Arm joints, no gripper")):
        med, wins = summary(rows, part)
        out += [f"## {title}", "", "| Dataset | License | No model | Stock | Community | Own fit |", "|---|---|---|---|---|---|"]
        out += [f"| {r['id']}{' (old)' if r['old'] else ''} | {r['license']} | " + " | ".join(f"{r[part][k]:.1f}" + (" (loo)" if k == "community" and r["loo"] else "")
                                                       for k in KEYS) + " |" for r in rows]
        out += [f"| median ({len(rows)}) | | " + " | ".join(f"{med[k]:.1f}" for k in KEYS) + " |", ""]
        out += [f"- {w}" for w in wins]
        for label, subset in (("old calibration", [r for r in rows if r["old"]]), ("new calibration", [r for r in rows if not r["old"]])):
            if subset:
                m, w = summary(subset, part)
                out += [f"- {label} ({len(subset)} arms): median " + ", ".join(f"{k} {m[k]:.1f}" for k in KEYS) + "; " + "; ".join(w)]
        out += [""]
    out += ["## Command", "", "```sh", "cd python",
            f"python ../benchmark/public_arms.py --model path/to/SO-ARM100/Simulation/SO101/{args.model.name} --fits fits "
            f"--arms {args.arms} --scan {args.scan} --report ../benchmark/results/public_arms.md", "```", ""]
    print("\n" + "\n".join(out))
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text("\n".join(out))


if __name__ == "__main__":
    main()
