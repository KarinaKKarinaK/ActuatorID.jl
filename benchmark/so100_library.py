"""Would an SO-100-only community entry beat library:sts3215-community on SO-100 arms? And SO-101-only on SO-101 arms?

    cd python && python ../benchmark/so100_library.py --report ../benchmark/results/so100_library.md

Uses the arms of library:sts3215-community (its source list), their stored plain fits in
benchmark/results/public_arms_fits (as benchmark/teleop_prior.py does) and the robot_type in each dataset's
meta/info.json. Episode 3 of each arm (never fitted) is scored, mrad RMS over the six joints, with:

    none        the command as the angle
    stock       the stock SO-101 MuJoCo model, as benchmark/public_arms.py scored it (its results table)
    community   the median of the other source arms' fits (leave-one-out: library:sts3215-community without this arm)
    same type   the median of the other source arms' fits of the same robot_type (an SO-100 or SO-101 entry)

No fitting, about a minute. Needs pip install 'actuatorid[lerobot]'.
"""

import argparse
import json
import re
import statistics
import sys
import tomllib
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import community_library as community  # noqa: E402

PYTHON = community.PYTHON
KEYS = ["none", "stock", "community", "same type"]


def stock_table():
    """{repo: stock mrad} from the all-joints table of benchmark/results/public_arms.md."""
    text = (HERE / "results" / "public_arms.md").read_text().split("## Arm joints")[0]
    out = {}
    for line in text.splitlines():
        cells = [c.strip() for c in line.strip("|").split("|")]
        if len(cells) == 6 and re.match(r"[\w.-]+/[\w.-]+", cells[0]):
            out[cells[0].split(" ")[0]] = float(cells[3])
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--report", type=Path, help="write the result as markdown here")
    args = parser.parse_args()

    import actuatorid
    from actuatorid.hub import download
    from actuatorid.hub import logs as hub_logs
    from actuatorid.sim import load_values

    names = community.NAMES
    arm = PYTHON / "actuatorid" / "so101.toml"
    source = tomllib.loads((PYTHON / "actuatorid" / "library" / "sts3215-community.toml").read_text())["metadata"]["source"]
    kinds = community.read_list()
    fits = HERE / "results" / "public_arms_fits"
    arms = [r for r in source if (fits / f"{r.replace('/', '__')}.toml").is_file()]
    missing = [r for r in source if r not in arms]
    fitted = {r: load_values(fits / f"{r.replace('/', '__')}.toml") for r in arms}
    kind = {}
    for r in arms:
        info = json.loads((Path(download(r, ["meta/info.json"])) / "meta" / "info.json").read_text())
        kind[r] = "so100" if "100" in str(info.get("robot_type")) else "so101"
    stock = stock_table()

    def score(values, test):
        angles = actuatorid.simulate_arm(arm, [values[n] for n in names], test["t"], test["commands"], test["angles"][0],
                                         acceleration=community.ramp(values, names))
        return 1000 * float(np.sqrt(np.mean((angles - test["angles"]) ** 2)))

    rows = []
    for r in arms:
        flags = community.KINDS[kinds[r]]
        test = hub_logs(r, names, "degrees", None, [community.EPISODES[-1]], community.calibration(flags))[0]
        others = [fitted[o] for o in arms if o != r]
        same = [fitted[o] for o in arms if o != r and kind[o] == kind[r]]
        rows.append({"id": r, "type": kind[r], "none": 1000 * float(np.sqrt(np.mean((test["commands"] - test["angles"]) ** 2))),
                     "stock": stock.get(r, float("nan")), "community": score(community.median(others, names), test),
                     "same type": score(community.median(same, names), test)})
        print(json.dumps(rows[-1]), flush=True)

    out = ["# SO-100 or SO-101 only community entries vs library:sts3215-community", "",
           "Script: benchmark/so100_library.py. Arms: the source list of library:sts3215-community with a stored plain fit in "
           f"benchmark/results/public_arms_fits ({len(arms)} of {len(source)}"
           + (f"; no stored fit: {', '.join(missing)}" if missing else "") + "). Held-out error, mrad RMS over the six "
           "joints, on episode 3 of each dataset (never fitted). community: median of the other arms' fits (leave-one-out). "
           "same type: median of the other arms' fits of the same robot_type. stock: benchmark/public_arms.py's stock "
           "SO-101 MuJoCo model column (results/public_arms.md).", ""]
    for t in ("so100", "so101"):
        sub = [r for r in rows if r["type"] == t]
        if not sub:
            continue
        med = {k: statistics.median(r[k] for r in sub if np.isfinite(r[k])) for k in KEYS}
        wins = sum(r["same type"] < r["community"] for r in sub)
        out += [f"## {t.upper().replace('SO', 'SO-')} arms ({len(sub)})", "", "| Dataset | No model | Stock | community | same type |",
                "|---|---|---|---|---|"]
        out += [f"| {r['id']} | " + " | ".join(f"{r[k]:.1f}" for k in KEYS) + " |" for r in sub]
        out += [f"| median | " + " | ".join(f"{med[k]:.1f}" for k in KEYS) + " |", "",
                f"- same type beats community on {wins} of {len(sub)}; median difference "
                f"{statistics.median(r['same type'] - r['community'] for r in sub):+.2f} mrad", ""]
    out += ["## Command", "", "```sh", "cd python", "python ../benchmark/so100_library.py --report ../benchmark/results/so100_library.md",
            "```", ""]
    print("\n".join(out))
    if args.report:
        args.report.write_text("\n".join(out))


if __name__ == "__main__":
    main()
