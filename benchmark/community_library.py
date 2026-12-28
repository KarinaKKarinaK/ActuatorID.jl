"""Build library/sts3215-community.toml from public SO-100/SO-101 LeRobot datasets, and score it leave-one-out.

    cd python && python ../benchmark/community_library.py --fits DIR          # fit missing datasets into DIR, score, print
    cd python && python ../benchmark/community_library.py --fits DIR --write  # also write actuatorid/library/sts3215-community.toml
    cd python && python ../benchmark/community_library.py --fits DIR --discover --max-new 2   # look for new datasets first

The datasets are listed in benchmark/community_datasets.txt, as benchmark/public_arms.py picked them (one per Hub
user, inside the stock model's joint ranges), each with the LeRobot calibration it was recorded in: old (before
0.2, mapped to the model's zeros as `--calibration old` does) or new. --discover searches the Hub for LeRobot datasets
not listed yet (most downloaded first, --scan of them) and keeps those with robot_type SO-100/SO-101, the six
SO-101 joints, a license in PERMISSIVE, fps 30 or more, 4 episodes or more and units proven from the data:
meta/stats.json past 100.5 (degrees) or main_ joint names (LeRobot before 0.2, degrees). Normalized, radians and
unproven ones are skipped with the reason. At most --max-new are fitted per run, each within --fit-timeout s;
with --write the fitted ones are appended to the list (degrees, or rejected with the reason), so the next run
skips them and the change shows in a diff. .github/workflows/community.yml runs this monthly and opens a PR.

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
normalized ones with a guessed --range-deg 200 are scored but not used. An arm whose own fit misses its held-out
episode by more than SANE times the median of the other arms' own fits is left out of BUILD too (printed with the
reason), so one broken dataset cannot move the entry. The community entry is the median of all BUILD arms; the
toml is rewritten only when that list of arms changes (or with --rewrite). Held-out error: RMS over all samples
and the six joints, mrad.
"""

import argparse
import json
import re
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
LIST = HERE / "community_datasets.txt"  # seed: picked by downloads, one arm, SO-101 joint names, 30 fps or more, real
KINDS = {"degrees": DEGREES, "guessed": GUESSED, "old": DEGREES + ["--calibration", "old"], "new": DEGREES + ["--calibration", "new"]}
PERMISSIVE = {"apache-2.0", "mit", "cc0-1.0", "cc-by-4.0", "bsd-3-clause", "bsd-2-clause", "odc-by"}
SEARCH = ["so100", "so101", "so-100", "so-101", "so_100", "so_101"]  # with the LeRobot tag
SIMULATED = re.compile(r"(^|[-_/])(sim|simulat\w*|isaac\w*|mujoco|genesis|gazebo)([-_/.]|$)", re.IGNORECASE)
NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
SANE = 3.0  # own held-out error at most this times the median of the other arms' own errors
EPISODES = [0, 1, 2, 3]
FIELDS = ["kp", "kv", "damping", "friction", "limit", "delay", "armature", "kp_load"]


def read_list(path=LIST):
    """{repo: kind} from the datasets list, in file order; kind is degrees, guessed or rejected."""
    out = {}
    for line in path.read_text().splitlines():
        words = line.split("#")[0].split()
        if words:
            out[words[0]] = words[1]
    return out


def append_list(added, path=LIST):
    """Append {repo: (kind, reason)} to the datasets list."""
    lines = [f"{repo} {kind}" + (f"  # {reason}" if reason else "") for repo, (kind, reason) in added.items()]
    with path.open("a") as f:
        f.write("".join(line + "\n" for line in lines))


def judge(repo, tags, info, stats):
    """(kind, reason): kind "degrees" if the dataset can join, else None and why not. No network: info and stats
    are the parsed meta/info.json and meta/stats.json (None if missing), tags the Hub tags of the dataset."""
    from actuatorid.hub import check_info

    license = next((t.split(":", 1)[1] for t in tags if t.startswith("license:")), None)
    if license not in PERMISSIVE:
        return None, f"license {license}"
    if SIMULATED.search(repo) or any(t.lower() in ("sim", "simulation", "simulated") for t in tags):
        return None, "simulated"
    if info is None:
        return None, "no meta/info.json"
    try:
        check_info(repo, info, NAMES)
    except ValueError as problem:
        return None, "robot_type" if "robot_type" in str(problem) else "joints"
    if (info.get("fps") or 0) < 30:
        return None, f"fps {info.get('fps')}"
    if (info.get("total_episodes") or 0) < len(EPISODES):
        return None, f"episodes {info.get('total_episodes')}"
    largest = None
    if stats:
        values = [abs(v) for key in ("action", "observation.state") for kind in ("min", "max")
                  for v in stats.get(key, {}).get(kind, [])]
        largest = max(values, default=None)
    if largest is not None and largest > 100.5:
        return "degrees", f"degrees (stats reach {largest:.0f})"
    names = info["features"]["action"].get("names")
    first = str((next(iter(names.values())) if isinstance(names, dict) else names)[0])
    if first.startswith("main_"):
        return "degrees", "degrees (main_ names, LeRobot before 0.2)"
    if largest is None:
        return None, "units unknown (no meta/stats.json)"
    if largest < 3.2:
        return None, "radians"
    return None, "normalized"


def sane(own, factor=SANE):
    """{repo: reason} of the arms in `own` ({repo: own held-out error}) that miss by more than `factor` times the
    median of the others."""
    out = {}
    for repo, error in own.items():
        others = [e for r, e in own.items() if r != repo and np.isfinite(e)]
        if others and not error <= factor * statistics.median(others):
            out[repo] = f"own held-out error {error:.1f} mrad, over {factor:g}x the median {statistics.median(others):.1f} of the others"
    return out


def discover(known, scan):
    """[(repo, license, reason)] of Hub datasets not in `known` that pass `judge`, most downloaded first, and
    Counter of the skip reasons; looks at the `scan` most downloaded matches."""
    from huggingface_hub import HfApi, hf_hub_download

    found = {}
    for term in SEARCH:
        for d in HfApi().list_datasets(filter="LeRobot", search=term, sort="downloads", limit=scan):
            found.setdefault(d.id, d)
    ranked = sorted((d for d in found.values() if d.id not in known), key=lambda d: -(d.downloads or 0))[:scan]

    def meta(d, name):
        if not any(t.startswith("license:") and t.split(":", 1)[1] in PERMISSIVE for t in d.tags or []):
            return None  # judge says why; saves the download
        try:
            return json.loads(Path(hf_hub_download(d.id, f"meta/{name}", repo_type="dataset")).read_text())
        except Exception:
            return None

    with ThreadPoolExecutor(8) as pool:
        checked = list(pool.map(lambda d: (d, judge(d.id, d.tags or [], meta(d, "info.json"), meta(d, "stats.json"))), ranked))
    skips = Counter()
    keep = []
    for d, (kind, reason) in checked:
        if kind:
            keep.append((d.id, next(t.split(":", 1)[1] for t in d.tags if t.startswith("license:")), reason))
        else:
            skips[re.sub(r" .*", "", reason) if reason.startswith(("license", "fps", "episodes")) else reason] += 1
    print(f"discover: {len(found)} LeRobot datasets match {SEARCH}, {len(ranked)} unlisted checked, {len(keep)} pass")
    for reason, n in skips.most_common():
        print(f"  skipped {n}: {reason}")
    return keep, skips


def license_of(repo):
    from huggingface_hub import HfApi

    card = HfApi().dataset_info(repo).card_data
    return (card or {}).get("license")


def fit(repo, flags, fits, timeout=None):
    """The fitted values file of `repo` in `fits`, fitted first (within `timeout` s) if it is not there."""
    out = fits / repo.replace("/", "__")
    if not Path(f"{out}.toml").is_file():
        cmd = [sys.executable, "-m", "actuatorid.calibrate", "--hf-dataset", repo, *flags, "--episodes", *map(str, EPISODES),
               "--ranges-k", "0", "--out", str(out),
               "--start", "actuatorid/so101_start.toml"]  # the plain fit: a neutral start, no prior toward the community values
        try:
            done = subprocess.run(cmd, capture_output=True, text=True, cwd=PYTHON, timeout=timeout)
        except subprocess.TimeoutExpired:
            raise RuntimeError(f"{repo}: fit over {timeout} s")
        Path(f"{out}.log").write_text(done.stdout + done.stderr)
        if done.returncode:
            raise RuntimeError(f"{repo}: {done.stderr.strip().splitlines()[-1:]}")
    return Path(f"{out}.toml")


def calibration(flags):
    """The LeRobot calibration a dataset fitted with `flags` is scored in: as fitted, auto for plain degrees."""
    return flags[flags.index("--calibration") + 1] if "--calibration" in flags else "auto" if flags == DEGREES else "new"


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
    parser.add_argument("--write", action="store_true", help="write the toml (if its arms changed) and append to the list")
    parser.add_argument("--rewrite", action="store_true", help="with --write, write the toml even if its arms did not change")
    parser.add_argument("--discover", action="store_true", help="search the Hub for datasets not in the list")
    parser.add_argument("--scan", type=int, default=300, help="with --discover, how many of the most downloaded matches to check")
    parser.add_argument("--max-new", type=int, default=20, help="with --discover, at most this many new datasets fitted")
    parser.add_argument("--fit-timeout", type=float, default=900, help="seconds per new dataset fit")
    parser.add_argument("--report", type=Path, help="also write the result as markdown here (a PR body)")
    args = parser.parse_args()
    args.fits.mkdir(parents=True, exist_ok=True)

    listed = read_list()
    saved = args.fits / "licenses.json"  # looked up once: later runs work with HF_HUB_OFFLINE=1
    licenses = json.loads(saved.read_text()) if saved.is_file() else {}
    new, report = [], []
    if args.discover:
        keep, skips = discover(set(listed), args.scan)
        new = keep[:args.max_new]
        for repo, license, reason in keep:
            print(f"  candidate {repo} ({license}, {reason})" + ("" if (repo, license, reason) in new else ", next run"))
            licenses[repo] = license
        report += [f"Discovery: {len(keep)} new candidates, {len(new)} fitted this run (cap {args.max_new}).", "",
                   "Skipped: " + ", ".join(f"{reason} {n}" for reason, n in skips.most_common()) + ".", ""]
    for repo, kind in listed.items():
        if kind != "rejected" and repo not in licenses:
            licenses[repo] = license_of(repo)
    saved.write_text(json.dumps(licenses, indent=1))
    datasets = [(repo, KINDS[kind]) for repo, kind in listed.items() if kind != "rejected"] + [(r, DEGREES) for r, _, _ in new]
    usable = [(repo, flags) for repo, flags in datasets if licenses[repo] in PERMISSIVE]
    for repo, _ in datasets:
        if licenses[repo] not in PERMISSIVE:
            print(f"skipped {repo}: license {licenses[repo]}")

    rejected = {}
    def tryfit(repo, flags):
        try:
            return fit(repo, flags, args.fits, args.fit_timeout if repo in {r for r, _, _ in new} else None)
        except RuntimeError as problem:
            rejected[repo] = f"fit failed: {str(problem).split(': ', 1)[-1]}"[:160]
    with ThreadPoolExecutor(2) as pool:
        files = {repo: path for repo, path in zip([r for r, _ in usable], pool.map(lambda d: tryfit(*d), usable)) if path}
    usable = [(repo, flags) for repo, flags in usable if repo in files]

    import actuatorid
    from actuatorid.hub import logs as hub_logs
    from actuatorid.sim import load_values

    arm = PYTHON / "actuatorid" / "so101.toml"
    names = [j["name"] for j in tomllib.loads((PYTHON / "actuatorid" / "so101_start.toml").read_text())["joint"]]
    fitted = {repo: load_values(path) for repo, path in files.items()}
    ours = load_values("library:sts3215-follower")

    def score(values, test):
        angles = actuatorid.simulate_arm(arm, [values[n] for n in names], test["t"], test["commands"], test["angles"][0],
                                         acceleration=ramp(values, names))
        return 1000 * float(np.sqrt(np.mean((angles - test["angles"]) ** 2)))

    tests, own = {}, {}
    for repo, flags in usable:
        units = flags[1]
        tests[repo] = hub_logs(repo, names, units, [200.0] if units == "normalized" else None, [EPISODES[-1]], calibration(flags))[0]
        own[repo] = score(fitted[repo], tests[repo])
    degrees = [repo for repo, flags in usable if flags != GUESSED]
    insane = sane({r: own[r] for r in degrees})
    for repo, reason in insane.items():
        print(f"rejected {repo}: {reason}")
    rejected |= insane
    from actuatorid.convention import outside  # a new dataset joins only inside the model's joint ranges, as listed ones were checked
    for repo in {r for r, _, _ in new} & set(tests):
        if repo not in rejected and (joints := outside([tests[repo]], names)):
            rejected[repo] = f"outside the model's joint ranges ({', '.join(joints)})"
            print(f"rejected {repo}: {rejected[repo]}")
    build = [repo for repo in degrees if repo not in rejected]

    rows = []
    for repo, flags in usable:
        test = tests[repo]
        others = [fitted[r] for r in build if r != repo]
        rows.append({"id": repo, "build": repo in build, "guessed": flags == GUESSED, "own": own[repo],
                     "library": score(ours, test), "loo": score(median(others, names), test),
                     "loo_none": score({n: {f: v for f, v in j.items() if f != "acceleration"} for n, j in median(others, names).items()}, test),
                     "loo_ours": score(median(others + [ours], names), test)})
        print(json.dumps(rows[-1]), flush=True)

    keys = ["library", "loo", "loo_none", "loo_ours", "own"]
    newset = {r for r, _, _ in new}
    table = ["| Dataset | " + " | ".join(keys) + " |", "|---|" + "---|" * len(keys)]
    for r in rows:
        note = " (units guessed)" if r["guessed"] else " (rejected)" if r["id"] in rejected else ""
        table.append(f"| {r['id']}{' (new)' if r['id'] in newset else ''}{note} | " + " | ".join(f"{r[k]:.1f}" for k in keys) + " |")
    for label, subset in (("all", rows), ("build", [r for r in rows if r["build"]])):
        table.append(f"| median, {label} ({len(subset)}) | " + " | ".join(f"{statistics.median(r[k] for r in subset):.1f}" for k in keys) + " |")
    wins = [f"loo beats library on {sum(r['loo'] < r['library'] for r in s)} of {len(s)} ({label})"
            for label, s in (("all", rows), ("build", [r for r in rows if r["build"]]))]
    print("\n" + "\n".join(table + wins))
    for repo, reason in rejected.items():
        print(f"rejected {repo}: {reason}")

    community = median([fitted[r] for r in build], names)
    loo = statistics.median(r["loo"] for r in rows if r["build"])
    print("\ncommunity values (median of", len(build), "arms):")
    for n in names:
        print(n, {k: round(v, 4) for k, v in community[n].items()})
    added = {r: ("rejected", rejected[r]) if r in rejected else ("degrees", "") for r in newset}
    joined = [r for r in newset if r in build]
    report += [f"New arms in the build: {', '.join(joined) or 'none'}. Arms in the build: {len(build)}, "
               f"leave-one-out median {loo:.1f} mrad (mrad, RMS of each arm's held-out episode 3).", ""]
    report += [f"- rejected {r}: {why}" for r, why in rejected.items()] + ([""] if rejected else [])
    report += table + [""] + wins
    if args.write:
        write(community, names, build, licenses, loo, args.rewrite)
        if added:
            append_list(added)
            print("appended to", LIST, added)
    if args.report:
        args.report.write_text("\n".join(report) + "\n")


def write(values, names, build, licenses, loo, rewrite=False):
    """Write the toml, unless its source list is already `build` (fits of the same data only move by noise)."""
    path = PYTHON / "actuatorid" / "library" / "sts3215-community.toml"
    if not rewrite and path.is_file() and tomllib.loads(path.read_text())["metadata"].get("source") == build:
        print("arms unchanged, kept", path)
        return
    lines = ["# Per joint and value, the median of `actuatorid-calibrate --hf-dataset` fits of public SO-100 and SO-101",
             f"# LeRobot datasets, all {'/'.join(sorted({licenses[r] for r in build}))} on the Hub. Made by benchmark/community_library.py; read with",
             "# \"library:sts3215-community\" wherever a values file is taken. A start for an arm nobody measured, not a fit",
             "# of it: the datasets are 30 to 60 fps teleoperation, so kp of shoulder_lift and elbow_flex is loosely pinned.",
             "[metadata]", 'servo = "sts3215"', 'role = "follower"', 'arm = "SO-100/SO-101, public LeRobot datasets"',
             'method = "median per joint and value of per-dataset fits (episodes 0 to 2 fitted, 3 held out); acceleration: '
             'the most common limit among the arms that chose one; old LeRobot calibration mapped to the model zeros"',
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
