"""Koch (Dynamixel) Hub fits: start at the community values with a prior toward them, vs plain fit vs community values.

    cd python && python ../benchmark/koch_prior.py --fits DIR --out rows.jsonl --report ../benchmark/results/koch_prior.md

The Koch sibling of benchmark/teleop_prior.py. Arms: the source list of library/koch-community.toml. For each,
episodes 0 to 2 are fitted and 3 held out, as in benchmark/koch_library.py, whose fits DIR holds (reused, not refitted):
  plain      the stored fit (actuatorid calibrate --servos dynamixel, neutral start koch_start.toml, no prior)
  community  the median of the other source arms' fits (leave-one-out), unfitted
  start      start at that community entry, no prior, refitted on episodes 0 to 2
  prior      the weight of PRIORS that scored best on episode 2 with episodes 0 and 1 fitted, then refitted on 0 to 2
Same fit settings as actuatorid calibrate (window 10 s, 40 iterations, acceleration chosen). Episode 3 never picks anything.
"""

import argparse
import json
import statistics
import sys
import time
import tomllib
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import community_library as community  # noqa: E402
from public_arms import rms  # noqa: E402

PYTHON = community.PYTHON
KEYS = ["plain", "community", "start", "prior"]


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--fits", type=Path, required=True, help="the --fits folder of benchmark/koch_library.py")
    parser.add_argument("--out", type=Path, required=True, help="one json row per arm, appended; a rerun skips done arms")
    parser.add_argument("--report", type=Path, help="write the result as markdown here")
    parser.add_argument("--only", nargs="*")
    args = parser.parse_args()
    import actuatorid
    from actuatorid.calibrate import PRIORS
    from actuatorid.convention import KOCH as names
    from actuatorid.hub import logs as hub_logs
    from actuatorid.sim import load_values

    arm = PYTHON / "actuatorid" / "koch.toml"
    source = tomllib.loads((PYTHON / "actuatorid/library/koch-community.toml").read_text())["metadata"]["source"]
    fitted = {r: load_values(args.fits / f"{r.replace('/', '__')}.toml") for r in source}
    done = {json.loads(l)["id"] for l in args.out.read_text().splitlines()} if args.out.is_file() else set()

    def simulate(values, log, acceleration):
        return actuatorid.simulate_arm(arm, [values[n] for n in names], log["t"], log["commands"], log["angles"][0],
                                       acceleration=acceleration)

    def score(values, log, acceleration):
        angles = simulate(values, log, acceleration)
        return {"all": rms(angles, log["angles"]), "arm": rms(angles, log["angles"], slice(0, 5))}

    def fit(logs, start, w):
        r = actuatorid.fit_arm(arm, logs, start, window=10.0, iterations=40, acceleration="fit", prior=w)
        return {j["name"]: j["values"] for j in r["joints"]}, r["acceleration"]

    for repo in source:
        if repo in done or (args.only and repo not in args.only):
            continue
        clock = time.time()
        logs = hub_logs(repo, names, "degrees", None, [0, 1, 2, 3], "old")
        test = logs[3]
        entry = community.median([fitted[r] for r in source if r != repo], names)
        start = [{k: v for k, v in entry[n].items() if k != "acceleration"} for n in names]  # as calibrate.teleop_start
        row = {"id": repo, "plain": score(fitted[repo], test, community.ramp(fitted[repo], names)),
               "community": score(entry, test, community.ramp(entry, names)), "val": {}}
        for w in PRIORS:
            v, a = fit(logs[:2], start, w)
            row["val"][str(w)] = score(v, logs[2], a)["all"]
        row["w"] = min(PRIORS, key=lambda w: row["val"][str(w)])
        for key, w in (("start", 0.0), ("prior", row["w"])):
            if key == "prior" and w == 0.0:
                row["prior"] = row["start"]
                continue
            v, a = fit(logs[:3], start, w)
            row[key] = score(v, test, a)
        row["seconds"] = round(time.time() - clock, 1)
        print(json.dumps(row), flush=True)
        with args.out.open("a") as f:
            f.write(json.dumps(row) + "\n")

    rows = {r["id"]: r for r in map(json.loads, args.out.read_text().splitlines())}
    rows = [rows[r] for r in source if r in rows]
    if args.report:
        args.report.write_text("\n".join(report(rows, PRIORS)) + "\n")


def report(rows, priors):
    n = len(rows)
    med = {p: {k: statistics.median(r[k][p] for r in rows) for k in KEYS} for p in ("all", "arm")}
    wins = lambda a, b, p="all": sum(r[a][p] < r[b][p] for r in rows)
    gain = med["all"]["plain"] - med["all"]["prior"]
    adopt = gain > 0.2 and wins("prior", "plain") > n / 2
    out = ["# Koch Hub fits: start at the community values with a prior toward them", "",
           f"Held-out error, mrad RMS, episode 3 of each of the {n} arms of library:koch-community (episodes 0 to 2 fitted; "
           "LeRobot before 0.2 data, Dynamixel, 30 fps). Plain: the stored fit of benchmark/koch_library.py (`actuatorid "
           "calibrate --servos dynamixel`, neutral start, no prior). Community: the median of the other arms' fits "
           "(leave-one-out), unfitted; the same entry is the start and the prior target, so no arm sees its own fit. "
           "Start: community start, no prior. Prior: the weight (" + ", ".join(map(str, priors)) + " rad) that scored best "
           "on episode 2 with episodes 0 and 1 fitted, then refitted on 0 to 2. Episode 3 never picks anything. "
           "Script: benchmark/koch_prior.py.", "",
           "| | Plain | Community | Start | Prior |", "|---|---|---|---|---|",
           f"| median, all six joints ({n}) | " + " | ".join(f"{med['all'][k]:.1f}" for k in KEYS) + " |",
           f"| median, arm joints ({n}) | " + " | ".join(f"{med['arm'][k]:.1f}" for k in KEYS) + " |", "",
           f"- all joints: prior beats plain on {wins('prior', 'plain')} of {n}, community on {wins('prior', 'community')} of {n}; "
           f"plain beats community on {wins('plain', 'community')} of {n}",
           f"- all joints: start alone beats plain on {wins('start', 'plain')} of {n}, community on {wins('start', 'community')} "
           f"of {n}; prior beats start on {wins('prior', 'start')} of {n}",
           f"- arm joints: prior beats plain on {wins('prior', 'plain', 'arm')} of {n}, community on "
           f"{wins('prior', 'community', 'arm')} of {n}",
           "- weights chosen: " + ", ".join(f"{w} on {sum(r['w'] == w for r in rows)}" for w in priors),
           f"- median time per arm (six or seven fits, download cached): {statistics.median(r['seconds'] for r in rows):.0f} s", "",
           f"Rule: adopt if the prior's median (all joints) is more than 0.2 mrad under plain and it beats plain on more "
           f"than half of the arms. Here: {gain:+.1f} mrad, {wins('prior', 'plain')} of {n}: "
           + ("adopted." if adopt else "not adopted."), "",
           "| Dataset | Plain | Community | Start | Prior | Weight |", "|---|---|---|---|---|---|"]
    out += [f"| {r['id']} | " + " | ".join(f"{r[k]['all']:.1f}" for k in KEYS) + f" | {r['w']} |"
            for r in rows]
    out += ["", "```sh", "cd python",
            "python ../benchmark/koch_library.py --model path/to/mujoco_menagerie/low_cost_robot_arm/low_cost_robot_arm.xml --fits fits",
            "python ../benchmark/koch_prior.py --fits fits --out koch_prior.jsonl --report ../benchmark/results/koch_prior.md",
            "```"]
    return out


if __name__ == "__main__":
    main()
