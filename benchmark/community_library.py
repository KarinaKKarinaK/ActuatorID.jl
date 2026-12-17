"""Build library/sts3215-community.toml from public SO-100/SO-101 LeRobot datasets, and score it leave-one-out.

    cd python && python ../benchmark/community_library.py --fits DIR          # fit missing datasets into DIR, score, print
    cd python && python ../benchmark/community_library.py --fits DIR --write  # also write actuatorid/library/sts3215-community.toml

Needs pip install 'actuatorid[lerobot]'. Each dataset is fitted as `actuatorid-calibrate --hf-dataset REPO
--episodes 0 1 2 3` does it (episodes 0 to 2 fitted, 3 held out); fits already in DIR are reused (about 2 min
each otherwise, two at a time). Then every arm's held-out episode is scored, unfitted, with:

    library     library:sts3215-follower (one arm of ours)
    loo         per joint and value, the median of the other arms' fits; acceleration limit: the most common
                one among the arms that chose one (at 30 fps "none" often wins the fit, but the servos ramp:
                LeRobot sets the same acceleration register on every arm)
    loo_none    the same without an acceleration limit
    loo_ours    loo with library:sts3215-follower counted as one more arm
    own         the arm's own fit (fitted on the same arm and session: a bound, not a fair test)

Only arms with a permissive license on the Hub and units known from the data build the medians (BUILD); the
normalized ones with a guessed --range-deg 200 are scored but not used. The community entry is the median
of all BUILD arms. Held-out error: RMS over all samples and the six joints, mrad.
"""

import argparse
import json
import os
import statistics
import subprocess
import sys
import tomllib
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from datetime import date
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
PYTHON = HERE.parent / "python"
sys.path.insert(0, str(PYTHON))

DEGREES = ["--units", "degrees"]
GUESSED = ["--units", "normalized", "--range-deg", "200"]  # LeRobot 0.2 normalized, calibrated range unknown
# (repo, units flags); picked by downloads: one arm, SO-101 joint names, 30 fps or more, teleoperated, real
DATASETS = [
    ("Rorschach4153/so101_60_new", DEGREES), ("BasedLukas/so101_test_8", DEGREES), ("Rorschach4153/so101_30_1", DEGREES),
    ("chrvngr/so101_grab", DEGREES), ("Stevenyu8888/so101_3d_grab", DEGREES), ("ReubenLim/so101_ball_in_cup", DEGREES),
    ("StrandsAgents/so101_arm1_fill_trim", DEGREES), ("RoboColosseum/so101-stack-cubes", DEGREES),
    ("sari-abdan/vial-sort-slots-100", DEGREES), ("5hadytru/so101_bench_real", GUESSED),
    ("MCeut/so101_lab_openBin_putCube", GUESSED), ("zacapa/SO101_AVE_07", GUESSED),
    ("VoicAndrei/so100_cubes_noaptea_companiilor_2", DEGREES), ("aaronsu11/so100_lego", DEGREES),
    ("sergiov2000/test_red_50_episodes", DEGREES), ("Odog16/so100_cube_stacking_v1", DEGREES), ("samsitol/so100_peg01", DEGREES),
]
PERMISSIVE = {"apache-2.0", "mit", "cc0-1.0", "cc-by-4.0", "bsd-3-clause", "bsd-2-clause", "odc-by"}
EPISODES = [0, 1, 2, 3]
FIELDS = ["kp", "kv", "damping", "friction", "limit", "delay", "armature", "kp_load"]


def license_of(repo):
    from huggingface_hub import HfApi

    card = HfApi().dataset_info(repo).card_data
    return (card or {}).get("license")


def fit(repo, flags, fits):
    """The fitted values file of `repo` in `fits`, fitted first if it is not there."""
    out = fits / repo.replace("/", "__")
    if not Path(f"{out}.toml").is_file():
        cmd = [sys.executable, "-m", "actuatorid.calibrate", "--hf-dataset", repo, *flags, "--episodes", *map(str, EPISODES),
               "--ranges-k", "0", "--out", str(out)]
        done = subprocess.run(cmd, capture_output=True, text=True, cwd=PYTHON)
        Path(f"{out}.log").write_text(done.stdout + done.stderr)
        if done.returncode:
            raise RuntimeError(f"{repo}: {done.stderr.strip().splitlines()[-1:]}")
    return Path(f"{out}.toml")


def ramp(values, names):
    return [values[n].get("acceleration", np.inf) for n in names]


def median(arms, names):
    """Per joint and value, the median over `arms` (name: values dicts); acceleration: the most common limit chosen."""
    out = {}
    for n in names:
        out[n] = {f: statistics.median(a[n][f] for a in arms) for f in FIELDS}
        chosen = Counter(a[n]["acceleration"] for a in arms if np.isfinite(a[n].get("acceleration", np.inf))).most_common(1)
        if chosen:
            out[n]["acceleration"] = chosen[0][0]
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--fits", type=Path, required=True, help="folder of the per-dataset fits (made if missing)")
    parser.add_argument("--write", action="store_true", help="write actuatorid/library/sts3215-community.toml")
    args = parser.parse_args()
    args.fits.mkdir(parents=True, exist_ok=True)

    saved = args.fits / "licenses.json"  # looked up once: later runs work with HF_HUB_OFFLINE=1
    licenses = json.loads(saved.read_text()) if saved.is_file() else {repo: license_of(repo) for repo, _ in DATASETS}
    saved.write_text(json.dumps(licenses, indent=1))
    usable = [(repo, flags) for repo, flags in DATASETS if licenses[repo] in PERMISSIVE]
    for repo, _ in DATASETS:
        if licenses[repo] not in PERMISSIVE:
            print(f"skipped {repo}: license {licenses[repo]}")
    with ThreadPoolExecutor(2) as pool:
        files = dict(zip([r for r, _ in usable], pool.map(lambda d: fit(*d, args.fits), usable)))

    import actuatorid
    from actuatorid.hub import logs as hub_logs
    from actuatorid.sim import load_values

    arm = PYTHON / "actuatorid" / "so101.toml"
    names = [j["name"] for j in tomllib.loads((PYTHON / "actuatorid" / "so101_start.toml").read_text())["joint"]]
    fitted = {repo: load_values(path) for repo, path in files.items()}
    ours = load_values("library:sts3215-follower")
    build = [repo for repo, flags in usable if flags == DEGREES]

    def score(values, test):
        angles = actuatorid.simulate_arm(arm, [values[n] for n in names], test["t"], test["commands"], test["angles"][0],
                                         acceleration=ramp(values, names))
        return 1000 * float(np.sqrt(np.mean((angles - test["angles"]) ** 2)))

    rows = []
    for repo, flags in usable:
        units = flags[1]
        test = hub_logs(repo, names, units, [200.0] if units == "normalized" else None, [EPISODES[-1]])[0]
        others = [fitted[r] for r in build if r != repo]
        rows.append({"id": repo, "build": repo in build, "own": score(fitted[repo], test), "library": score(ours, test),
                     "loo": score(median(others, names), test),
                     "loo_none": score({n: {f: v for f, v in j.items() if f != "acceleration"} for n, j in median(others, names).items()}, test),
                     "loo_ours": score(median(others + [ours], names), test)})
        print(json.dumps(rows[-1]), flush=True)

    keys = ["library", "loo", "loo_none", "loo_ours", "own"]
    print("\n| Dataset | " + " | ".join(keys) + " |\n|---|" + "---|" * len(keys))
    for r in rows:
        print(f"| {r['id']}{'' if r['build'] else ' (units guessed)'} | " + " | ".join(f"{r[k]:.1f}" for k in keys) + " |")
    for label, subset in (("all", rows), ("units known", [r for r in rows if r["build"]])):
        print(f"| median, {label} ({len(subset)}) | " + " | ".join(f"{statistics.median(r[k] for r in subset):.1f}" for k in keys) + " |")
        wins = sum(r["loo"] < r["library"] for r in subset)
        print(f"loo beats library on {wins} of {len(subset)} ({label})")

    community = median([fitted[r] for r in build], names)
    loo = statistics.median(r["loo"] for r in rows if r["build"])
    print("\ncommunity values (median of", len(build), "arms):")
    for n in names:
        print(n, {k: round(v, 4) for k, v in community[n].items()})
    if args.write:
        write(community, names, build, licenses, loo)


def write(values, names, build, licenses, loo):
    path = PYTHON / "actuatorid" / "library" / "sts3215-community.toml"
    lines = ["# Per joint and value, the median of `actuatorid-calibrate --hf-dataset` fits of public SO-100 and SO-101",
             "# LeRobot datasets, all apache-2.0 on the Hub. Made by benchmark/community_library.py; read with",
             "# \"library:sts3215-community\" wherever a values file is taken. A start for an arm nobody measured, not a fit",
             "# of it: the datasets are 30 to 60 fps teleoperation, so kp of shoulder_lift and elbow_flex is loosely pinned.",
             "[metadata]", 'servo = "sts3215"', 'role = "follower"', 'arm = "SO-100/SO-101, public LeRobot datasets"',
             'method = "median per joint and value of per-dataset fits (episodes 0 to 2 fitted, 3 held out); acceleration: '
             'the most common limit among the arms that chose one"',
             'data = "30 to 60 fps teleoperation with contact; kp of shoulder_lift and elbow_flex loosely pinned"',
             f'date = "{date.today()}"', "source = [" + ", ".join(f'"{r}"' for r in build) + "]",
             "licenses = [" + ", ".join(sorted({f'"{licenses[r]}"' for r in build})) + "]",
             f"n_arms = {len(build)}",
             f"heldout_mrad = {loo:.1f}  # median over the arms of their episode 3, scored with the median of the other arms"]
    for n in names:
        lines += ["", "[[joint]]", f'name = "{n}"'] + [f"{k} = {v:.10g}" for k, v in values[n].items()]
    path.write_text("\n".join(lines) + "\n")
    print("wrote", path)


if __name__ == "__main__":
    main()
