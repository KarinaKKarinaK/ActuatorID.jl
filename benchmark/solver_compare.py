"""Record the numbers that depend on the adaptive ODE solver, and compare two such records.

    python benchmark/solver_compare.py --out before.json                    # with one version of the code
    python benchmark/solver_compare.py --out after.json --against before.json

Runs python/test_actuatorid.py and keeps its output lines, then runs actuatorid-calibrate with
its default settings on hardware/logs_2026_12_15/manual/follower_logs (the last log, side_steps,
is held out) and keeps every fitted value and the held-out error per joint. With --against it
prints the largest differences: relative for the fitted values (scale floored at 1e-6, so a
value fitted to zero counts by its absolute change), absolute in mrad for the held-out errors
and for the numbers printed by the test.

Set ACTUATORID_JL_PATH to the checkout to time, as for any development use of the package.
"""

import argparse
import json
import re
import subprocess
import sys
import tempfile
import time
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
NUMBER = re.compile(r"-?\d+(?:\.\d+)?")


def record():
    out = {}
    start = time.perf_counter()
    test = subprocess.run([sys.executable, str(ROOT / "python" / "test_actuatorid.py")], check=True,
                          capture_output=True, text=True, cwd=ROOT)
    out["test_seconds"] = time.perf_counter() - start
    # the test's own lines, without juliapkg's install log
    out["test_lines"] = [line for line in test.stdout.splitlines() if line.strip() and not line.startswith(("[juliapkg]", " "))]

    from actuatorid import calibrate

    logs = sorted(str(p) for p in (ROOT / "hardware" / "logs_2026_12_15" / "manual" / "follower_logs").glob("*.csv"))
    with tempfile.TemporaryDirectory() as folder:
        start = time.perf_counter()
        calibrate.main(logs + ["--out", str(Path(folder) / "follower")])
        out["calibrate_seconds"] = time.perf_counter() - start
        with open(Path(folder) / "follower.toml", "rb") as file:
            joints = tomllib.load(file)["joint"]
    out["joints"] = {j["name"]: {k: v for k, v in j.items() if k != "name"} for j in joints}
    return out


def compare(after, before):
    print("python/test_actuatorid.py")
    worst_line = 0.0
    lines = [[line for line in run["test_lines"] if not line.startswith(("[juliapkg]", " "))] for run in (after, before)]
    for a, b in zip(*lines):
        print(f"  before: {b}\n  after:  {a}")
        na, nb = [float(x) for x in NUMBER.findall(a)], [float(x) for x in NUMBER.findall(b)]
        if len(na) == len(nb):
            worst_line = max([worst_line] + [abs(x - y) for x, y in zip(na, nb)])
        else:
            print("  (different numbers of values)")
    print(f"  largest change of a printed number: {worst_line:.3g}")

    print("\nfollower_logs, actuatorid-calibrate (held out: side_steps)")
    print(f"{'joint':<15}{'held-out before':>17}{'after':>10}{'change':>10}{'max rel. value change':>24}")
    worst_mrad, worst_rel, where = 0.0, 0.0, ""
    for name, b in before["joints"].items():
        a = after["joints"][name]
        mrad = abs(a["heldout_mrad"] - b["heldout_mrad"])
        rel, key = max((abs(a[k] - b[k]) / max(abs(a[k]), abs(b[k]), 1e-6), k) for k in b if k != "heldout_mrad")
        print(f"{name:<15}{b['heldout_mrad']:17.4f}{a['heldout_mrad']:10.4f}{mrad:10.2e}{rel:16.2e} ({key})")
        worst_mrad = max(worst_mrad, mrad)
        if rel > worst_rel:
            worst_rel, where = rel, f"{name} {key}"
    print(f"\nlargest held-out change {worst_mrad:.2e} mrad, largest relative value change {worst_rel:.2e}" + (f" ({where})" if where else ""))
    print(f"test_actuatorid.py {before['test_seconds']:.1f} s -> {after['test_seconds']:.1f} s, "
          f"calibrate {before['calibrate_seconds']:.1f} s -> {after['calibrate_seconds']:.1f} s")


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--out", required=True, help="JSON file to write the numbers to")
    parser.add_argument("--against", help="JSON file of an earlier run to compare with")
    args = parser.parse_args()
    out = record()
    Path(args.out).write_text(json.dumps(out, indent=1))
    if args.against:
        compare(out, json.loads(Path(args.against).read_text()))


if __name__ == "__main__":
    main()
