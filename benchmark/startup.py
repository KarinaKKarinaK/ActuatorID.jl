"""Time the first use of the Python package as a new user meets it.

    python benchmark/startup.py                 # fresh venv and fresh Julia depot in a temp folder
    python benchmark/startup.py --keep DIR      # reuse DIR: the second run times a warm install

Makes a venv, installs `python/` into it, points its juliapkg.json at this checkout (so the
Julia code timed is the code here, not the released one), and uses an empty depot first in
JULIA_DEPOT_PATH, so the Julia registry, every package and every precompile cache is fetched and
built from scratch. The path ends in ":" to keep Julia's own depot behind it, as a user has it:
without it Julia recompiles its standard library, about 50 s no user waits for. Julia itself is taken from PATH (a user without Julia also downloads it once).

Then two processes run the same steps one after the other. The first one meets an empty depot,
the second one a warm one. Each step is timed:

    import       import actuatorid (Python only)
    resolve      juliapkg installs and precompiles the Julia packages (the precompile part is
                 read from Pkg's "precompiled in N seconds" lines and shown on its own)
    start        import juliacall: Julia starts and loads PythonCall
    load         using ActuatorID
    fit 1, 2     actuatorid.fit, a stiff single-joint fit of a real SO-101 log, twice
    arm 1, 2     actuatorid.fit_arm, a whole SO-101 arm with the CLI's settings, twice

The second call of a fit is the fit itself, the first minus the second is compiling it.
Julia runs on 4 threads.
"""

import argparse
import json
import os
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def child():
    """The timed steps, run inside the test venv. Prints one JSON line."""
    times = {}

    def step(name, run):
        start = time.perf_counter()
        out = run()
        times[name] = time.perf_counter() - start
        print(f"  {name:<11}{times[name]:8.1f} s", file=sys.stderr, flush=True)
        return out

    actuatorid = step("import", lambda: __import__("actuatorid"))
    import juliapkg

    step("resolve", juliapkg.resolve)
    step("start", lambda: __import__("juliacall"))
    step("load", lambda: actuatorid.fit)

    import numpy as np

    logs = ROOT / "hardware" / "logs"
    log = actuatorid.load_log(logs / "so101_wrist_roll_1.csv")
    for k in (1, 2):
        result = step(f"fit {k}", lambda: actuatorid.fit(log, stiff=True))
        assert result["converged"]

    names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
    data = np.genfromtxt(logs / "so101_arm_small.csv", delimiter=",", names=True)
    arm_log = {"t": data["t"], "commands": np.column_stack([data[f"command_{n}"] for n in names]),
               "angles": np.column_stack([data[f"angle_{n}"] for n in names])}
    start = [dict(kp=17.8 * p / 16, kv=1.0 * p / 16, damping=0.3, friction=0.05, limit=1.5, delay=0.008, armature=0.028)
             for p in (16, 32, 32, 16, 16, 16)]
    arm = ROOT / "validation" / "data" / "arm" / "arm.toml"
    for k in (1, 2):
        step(f"arm {k}", lambda: actuatorid.fit_arm(arm, [arm_log], start, window=10.0, iterations=40))
    print(json.dumps(times))


def run(command, **kwargs):
    print("$", " ".join(str(c) for c in command), file=sys.stderr, flush=True)
    return subprocess.run(command, check=True, **kwargs)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--keep", help="folder for the venv and depot, kept afterwards (default: a temp folder)")
    parser.add_argument("--python", default="3.12", help="Python version for the venv (default 3.12)")
    args = parser.parse_args()
    base = Path(args.keep or tempfile.mkdtemp(prefix="actuatorid-startup-")).resolve()
    base.mkdir(parents=True, exist_ok=True)
    venv, depot = base / "venv", base / "depot"
    python = venv / "bin" / "python"

    times = {}
    if not python.exists():
        start = time.perf_counter()
        run(["uv", "venv", "--quiet", "--python", args.python, str(venv)])
        run(["uv", "pip", "install", "--quiet", "--python", str(python), str(ROOT / "python")])
        times["pip install"] = time.perf_counter() - start
        site = Path(subprocess.check_output([str(python), "-c", "import actuatorid, os; print(os.path.dirname(actuatorid.__file__))"], text=True).strip())
        spec = json.loads((site / "juliapkg.json").read_text())
        spec["packages"]["ActuatorID"] = {"uuid": spec["packages"]["ActuatorID"]["uuid"], "path": str(ROOT), "dev": True}
        (site / "juliapkg.json").write_text(json.dumps(spec, indent=2))

    env = dict(os.environ, JULIA_DEPOT_PATH=f"{depot}:", PYTHON_JULIACALL_THREADS="4", JULIA_NUM_THREADS="4",
               JULIA_NUM_PRECOMPILE_TASKS="4", PYTHON_JULIACALL_HANDLE_SIGNALS="yes", PYTHONPATH="")
    env.pop("ACTUATORID_JL_PATH", None)
    runs = []
    for label in ("first process", "second process"):
        print(f"{label}:", file=sys.stderr, flush=True)
        child_run = subprocess.Popen([str(python), str(Path(__file__).resolve()), "--child"], env=env, cwd=base,
                                     stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        precompiled = 0.0
        for line in child_run.stderr:  # Julia's output, passed on and searched for precompile times
            sys.stderr.write(line)
            precompiled += sum(float(s) for s in re.findall(r"precompiled in ([0-9.]+) seconds", line))
        out = child_run.stdout.read()
        if child_run.wait():
            sys.exit(f"{label} failed")
        times_run = json.loads(out.strip().splitlines()[-1])
        times_run[" precompile"] = precompiled
        runs.append(times_run)

    print(f"\nfolder: {base}")
    if "pip install" in times:
        print(f"pip install {times['pip install']:.1f} s")
    print(f"{'step':<13}{'first':>8}{'second':>8}   (seconds; first process: empty depot, second: warm)")
    order = list(runs[0])
    order.insert(order.index("resolve") + 1, order.pop(order.index(" precompile")))
    for name in order:
        print(f"{name:<13}{runs[0][name]:8.1f}{runs[1][name]:8.1f}")
    for k, r in enumerate(runs):
        total = sum(r.values())
        total -= r[" precompile"]
        fits = 2 * (r["fit 2"] + r["arm 2"])
        print(f"process {k + 1}: {total:.1f} s in all, {fits:.1f} s fitting, {total - fits:.1f} s overhead")


if __name__ == "__main__":
    child() if sys.argv[1:] == ["--child"] else main()
