"""Fit with a prior toward the community values vs plain fit vs community values, on the public-arm benchmark.

    cd python && python ../benchmark/teleop_prior.py --out rows.jsonl

For each arm of benchmark/results/public_arms.md: episodes 0 to 2 are fitted, 3 is held out, as there.
  plain      the stored fit in benchmark/results/public_arms_fits (actuatorid calibrate, neutral start)
  community  library:sts3215-community, or for an arm in its source list the median of the other source arms (loo)
  prior w    start at that community entry, prior w rad toward it, same settings as calibrate otherwise
  chosen     the w picked by fitting episodes 0 and 1 and scoring episode 2 (the held-out episode is never used)
"""

import argparse
import json
import re
import sys
import time
import tomllib
from pathlib import Path

import numpy as np

ROOT = Path.cwd().parent
sys.path.insert(0, str(ROOT / "benchmark"))
import community_library as community  # noqa: E402

GRID = [0.0, 0.001, 0.003, 0.01, 0.03]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--only", nargs="*")
    args = parser.parse_args()
    import actuatorid
    from actuatorid.hub import logs as hub_logs
    from actuatorid.sim import load_values

    table = (ROOT / "benchmark/results/public_arms.md").read_text().split("## Arm joints")[0]
    arms = [(m.group(1), bool(m.group(2))) for m in re.finditer(r"^\| (\S+?)( \(old\))? \| [a-z0-9.-]+ \|", table, re.M)]
    names = community.NAMES
    arm = ROOT / "python/actuatorid/so101.toml"
    source = tomllib.loads((ROOT / "python/actuatorid/library/sts3215-community.toml").read_text())["metadata"]["source"]
    fits = ROOT / "benchmark/results/public_arms_fits"
    fitted = {r: load_values(p) for r in set(source) | {a for a, _ in arms} if (p := fits / f"{r.replace('/', '__')}.toml").is_file()}
    shipped = load_values("library:sts3215-community")
    done = {json.loads(l)["id"] for l in args.out.read_text().splitlines()} if args.out.is_file() else set()

    def score(values, log, acceleration):
        angles = actuatorid.simulate_arm(arm, [values[n] for n in names], log["t"], log["commands"], log["angles"][0], acceleration=acceleration)
        return 1000 * float(np.sqrt(np.mean((angles - log["angles"]) ** 2)))

    def fit(logs, start, w):
        r = actuatorid.fit_arm(arm, logs, [start[n] for n in names], window=10.0, iterations=40, acceleration="fit", prior=w)
        return {j["name"]: j["values"] for j in r["joints"]}, r["acceleration"]

    for repo, old in arms:
        if repo in done or (args.only and repo not in args.only):
            continue
        clock = time.time()
        logs = hub_logs(repo, names, "degrees", None, [0, 1, 2, 3], "old" if old else "new")
        test = logs[3]
        loo = repo in source
        entry = community.median([fitted[r] for r in source if r != repo and r in fitted], names) if loo else shipped
        row = {"id": repo, "loo": loo, "plain": score(fitted[repo], test, community.ramp(fitted[repo], names)),
               "community": score(entry, test, community.ramp(entry, names)), "val": {}, "fixed": {}}
        for w in GRID:
            v, a = fit(logs[:2], entry, w)
            row["val"][w] = score(v, logs[2], a)
        row["w"] = min(GRID, key=lambda w: row["val"][w])
        for w in sorted({0.0, row["w"]}):  # the chosen weight, and the community start without a prior
            v, a = fit(logs[:3], entry, w)
            row["fixed"][w] = score(v, test, a)
        row["chosen"] = row["fixed"][row["w"]]
        row["seconds"] = time.time() - clock
        print(json.dumps(row), flush=True)
        with args.out.open("a") as f:
            f.write(json.dumps(row) + "\n")


if __name__ == "__main__":
    main()
