"""Spread of the fitted values over the public arms of benchmark/results/public_arms.md, for actuatorid-passport.

    python benchmark/public_spread.py --out python/actuatorid/public_arms.toml

DIR is the --fits folder of benchmark/public_arms.py (one <user>__<name>.toml per dataset). Only the arms in the
table of public_arms.md are used. Per joint and value: the number of arms, the 25th, 50th and 75th percentile;
for the acceleration limit, how many arms chose one.
"""

import argparse
import re
import tomllib
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
KEYS = ("kp", "kv", "damping", "friction", "limit", "delay", "armature")


def arms(report):
    """Dataset names of the first table of a public_arms.md report."""
    table = report.split("## All six joints")[1].split("\n- ")[0]
    return [m.group(1) for m in re.finditer(r"^\| (\S+/\S+?)(?: \(old\))? \|", table, re.MULTILINE)]


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--fits", type=Path, default=HERE / "results" / "public_arms_fits")
    parser.add_argument("--report", type=Path, default=HERE / "results" / "public_arms.md")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    text = args.report.read_text()
    names = arms(text)
    fits = [tomllib.loads((args.fits / f"{name.replace('/', '__')}.toml").read_text())["joint"] for name in names]
    date = re.search(r"\((\d{4}-\d{2}-\d{2})\)", text).group(1)
    lines = [f"# Spread of the own fits of the {len(fits)} public SO-100/SO-101 arms of benchmark/results/public_arms.md ({date}),",
             "# made by benchmark/public_spread.py. Teleoperation at 30 to 60 fps: kp of shoulder_lift and elbow_flex is loosely pinned.",
             f'[metadata]\nn_arms = {len(fits)}\ndate = "{date}"\nsource = "benchmark/results/public_arms.md"\n']
    for i, joint in enumerate(fits[0]):
        lines.append(f'[[joint]]\nname = "{joint["name"]}"')
        for key in KEYS:
            values = np.array([fit[i][key] for fit in fits])
            q25, q50, q75 = np.percentile(values, [25, 50, 75])
            lines.append(f"{key} = [{q25:.4g}, {q50:.4g}, {q75:.4g}]")
        chose = sum(np.isfinite(fit[i].get("acceleration", np.inf)) for fit in fits)
        lines.append(f"acceleration_arms = {chose}\n")
    args.out.write_text("\n".join(lines))
    print(f"wrote {args.out}: {len(fits)} arms")


if __name__ == "__main__":
    main()
