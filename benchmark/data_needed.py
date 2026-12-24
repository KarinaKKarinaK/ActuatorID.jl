"""How many minutes of motion does a fit need, how long does it take, and does a better start help?

    cd python && python ../benchmark/data_needed.py --out OUT [--jobs 3] [--stock-model so101_new_calib.xml]
    cd python && python ../benchmark/data_needed.py --out OUT --cli [--threads 3]    # time the whole command
    cd python && python ../benchmark/data_needed.py --out OUT --table                 # the table from OUT/results.jsonl
    cd python && python ../benchmark/data_needed.py --out ../benchmark/results/data_needed.jsonl --table   # the table below, from our run

Both SO-101s of 2026-12-15 (hardware/logs_2026_12_15). The pool per arm is every log recorded the
way `actuatorid-calibrate --record` records (10 to 15 s, mid, high and side poses): manual/<arm>_logs
(the --record run itself: steps, random and small moves), manual/<arm>_heldout*, more/<arm>_heldout_a
and _c (random moves), 6.5 minutes per arm. more/<arm>_heldout_b is the locked test set and never fitted.

For 0.5, 1, 2 and 4 minutes, 5 random subsets each (seeds 1 to 5: the pool shuffled, logs taken until
the minutes are reached), plus the whole pool and two fixed routines: "record" (the 9 logs the --record
run fitted, mid_random2 kept out as the CLI does) and "quick" (the 3 logs of --quick's plan). Every set is fitted
as actuatorid-calibrate fits it (fit_arm, window 10 s, acceleration limit chosen on the logs) from three
starts: "neutral" (so101_start.toml, the default), "community" (library:sts3215-community) and "stock"
(the stock MuJoCo model's kp, kv, damping, friction, armature and force limit, delay and kp_load from
so101_start.toml; needs --stock-model), at 40 iterations (the CLI's). Up to 2 minutes and the two routines
are also fitted at 20 iterations from neutral and community, and from the stock start.

Score: mrad RMS per locked log over all joints and samples, mean over the six logs, as
hardware/leader_all_data.py scores. Each fit runs on one Julia thread, --jobs at a time; the time is the
fit_arm call alone (Julia already started and compiled). --cli times the whole command a user runs,
start to finish, on --threads threads. Results append to OUT/results.jsonl; a rerun skips what is done.
"""
import argparse
import json
import multiprocessing
import os
import random
import statistics
import subprocess
import sys
import time
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
L = ROOT / "hardware" / "logs_2026_12_15"
NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
FIELDS = ["kp", "kv", "damping", "friction", "limit", "delay", "armature", "kp_load"]
POOL = {"follower": ["manual/follower_logs", "manual/follower_heldout_cold", "manual/follower_heldout_warm",
                     "more/follower_heldout_a", "more/follower_heldout_c"],
        "leader": ["manual/leader_logs", "manual/leader_heldout", "manual/leader_heldout_warm",
                   "more/leader_heldout_a", "more/leader_heldout_c"]}
MINUTES = [0.5, 1, 2, 4]
SEEDS = range(1, 6)
SHORT = ["0.5 min", "1 min", "2 min", "record", "quick"]  # the sets also fitted at 20 iterations and from the stock start
LIBRARY = {"follower": "sts3215-follower", "leader": "sts3215-leader"}


def csvs(folder):
    return sorted(p for p in (L / folder).glob("*.csv") if p.name != "temperatures.csv")


def pool(arm):
    return [p for folder in POOL[arm] for p in csvs(folder)]


def locked(arm):
    return csvs(f"more/{arm}_heldout_b")


def seconds(path):
    with open(path) as f:
        return float(f.readlines()[-1].split(",")[0])


def subset(logs, minutes, seed):
    """The pool shuffled with `seed`, logs taken in that order until `minutes` of motion."""
    order = logs[:]
    random.Random(seed).shuffle(order)
    chosen, total = [], 0.0
    for p in order:
        if total >= 60 * minutes - 1:
            break
        chosen.append(p)
        total += seconds(p)
    return sorted(chosen)


def sets(arm):
    """(label, seed, logs) of every set fitted for `arm`."""
    logs = pool(arm)
    record = [p for p in csvs(f"manual/{arm}_logs") if p.name != "mid_random2.csv"]
    quick = [L / f"manual/{arm}_logs/{n}.csv" for n in ("mid_steps", "mid_random1", "mid_small")]
    out = [(f"{m:g} min", s, subset(logs, m, s)) for m in MINUTES for s in SEEDS]
    return out + [("all", 0, logs), ("record", 0, record), ("quick", 0, quick)]


def starts(stock_model):
    from actuatorid.library import path as library_path

    def read(path):
        with open(path, "rb") as f:
            joints = {j["name"]: j for j in tomllib.load(f)["joint"]}
        return [{k: float(joints[n][k] if k in joints[n] else neutral[i][k]) for k in FIELDS} for i, n in enumerate(NAMES)]

    neutral = [{"kp_load": 0.0}] * len(NAMES)  # what so101_start.toml may leave out
    neutral = read(ROOT / "python" / "actuatorid" / "so101_start.toml")
    out = {"neutral": neutral, "community": read(library_path("sts3215-community"))}
    if stock_model:
        import mujoco
        from actuatorid.sim import motors

        model = mujoco.MjModel.from_xml_path(stock_model)
        _, actuators = motors(model, NAMES)
        stock = []
        for n, a, start in zip(NAMES, actuators, neutral):
            dof = model.jnt_dofadr[model.joint(n).id]
            values = {"kp": model.actuator_gainprm[a, 0], "kv": -model.actuator_biasprm[a, 2], "limit": model.actuator_forcerange[a, 1],
                      "damping": model.dof_damping[dof], "friction": model.dof_frictionloss[dof], "armature": model.dof_armature[dof]}
            # a value the stock model leaves at zero starts from the neutral servo's, as the fit cannot leave zero
            stock.append({**start, **{k: float(v) if v > 0 else start[k] for k, v in values.items()}})
        out["stock"] = stock
    return out


def score(joints, acceleration, logs):
    import numpy as np

    import actuatorid
    from actuatorid.calibrate import HERE

    errors = []
    for log in logs:
        pred = actuatorid.simulate_arm(HERE / "so101.toml", joints, log["t"], log["commands"], log["angles"][0], acceleration=acceleration)
        errors.append(1000 * float(np.sqrt(np.mean((pred - log["angles"]) ** 2))))
    return float(np.mean(errors))


_STATE = {}


def _init(stock_model):
    t0 = time.perf_counter()
    import actuatorid
    from actuatorid.calibrate import HERE, read_logs

    _STATE["starts"] = starts(stock_model)
    _STATE["locked"] = {arm: read_logs([str(p) for p in locked(arm)], NAMES) for arm in POOL}
    warm = read_logs([str(L / "manual/follower_logs/mid_small.csv")], NAMES)  # compiles the fit before any timing
    actuatorid.fit_arm(HERE / "so101.toml", warm, _STATE["starts"]["neutral"], window=10.0, iterations=2, acceleration="fit")
    _STATE["ready"] = time.perf_counter() - t0


def _run(job):
    import actuatorid
    from actuatorid.calibrate import HERE, read_logs

    logs = read_logs([str(p) for p in job["logs"]], NAMES)
    t0 = time.perf_counter()
    result = actuatorid.fit_arm(HERE / "so101.toml", logs, _STATE["starts"][job["start"]], window=10.0,
                                iterations=job["iterations"], acceleration="fit")
    took = time.perf_counter() - t0
    acceleration = [float(a) for a in result["acceleration"]]
    mrad = score(result["joints"], acceleration, _STATE["locked"][job["arm"]])
    values = {j["name"]: {k: float(v) for k, v in j["values"].items()} for j in result["joints"]}
    return {**job, "logs": [str(p.relative_to(L)) for p in job["logs"]], "mrad": mrad, "fit_s": took, "startup_s": _STATE["ready"],
            "acceleration": acceleration, "values": values}


def jobs(have_stock):
    out = []
    for arm in POOL:
        for label, seed, logs in sets(arm):
            minutes = sum(seconds(p) for p in logs) / 60
            small = label in SHORT
            for start in ["neutral", "community"] + (["stock"] if have_stock and small else []):
                for iterations in (40, 20) if small and start != "stock" else (40,):
                    out.append({"id": f"{arm}/{start}/{iterations}/{label}/{seed}", "arm": arm, "start": start, "iterations": iterations,
                                "set": label, "seed": seed, "minutes": minutes, "logs": logs})
    return sorted(out, key=lambda j: -j["minutes"])  # longest first, for an even load


def library_rows():
    """Library entries scored on the locked sets, unfitted: what a user gets with 0 minutes recorded."""
    from actuatorid.calibrate import read_logs
    from actuatorid.library import path as library_path
    from actuatorid.sim import acceleration_limits, load_values

    rows = {}
    for arm in POOL:
        logs = read_logs([str(p) for p in locked(arm)], NAMES)
        for name in (LIBRARY[arm], "sts3215-community"):
            file = str(library_path(name))
            rows[(arm, name)] = score([load_values(file)[n] for n in NAMES], acceleration_limits(file), logs)
    return rows


def table(out):
    rows = [json.loads(line) for line in open(out if out.is_file() else out / "results.jsonl")]
    groups = {}
    for r in rows:
        groups.setdefault((r["arm"], r["set"], r["start"], r["iterations"]), []).append(r)
    order = [f"{m:g} min" for m in MINUTES] + ["quick", "record", "all"]
    lines = []
    for arm in POOL:
        lines += [f"\n### {arm.capitalize()}\n", "| Data | Minutes | Start | Iterations | mrad, median | min to max | fit s, median | min to max |",
                  "|---|---|---|---|---|---|---|---|"]
        for label in order:
            for start in ("neutral", "community", "stock"):
                for iterations in (40, 20):
                    g = groups.get((arm, label, start, iterations))
                    if not g:
                        continue
                    e, s, m = [r["mrad"] for r in g], [r["fit_s"] for r in g], [r["minutes"] for r in g]
                    spread = lambda v, d: f"{min(v):.{d}f} to {max(v):.{d}f}" if len(v) > 1 else ""  # noqa: E731
                    lines.append(f"| {label} | {statistics.median(m):.2f} | {start} | {iterations} | {statistics.median(e):.2f} | {spread(e, 2)} | "
                                 f"{statistics.median(s):.0f} | {spread(s, 0)} |")
    print("\n".join(lines))
    started = [r["startup_s"] for r in rows]
    print(f"\n{len(rows)} fits; Julia start and first compile per worker {min(started):.0f} to {max(started):.0f} s (not in the fit times)")


def cli(out, threads):
    """The whole actuatorid-calibrate command on the follower's --record logs, as a user runs it, timed."""
    from actuatorid.library import path as library_path

    record = [p for p in csvs("manual/follower_logs") if p.name != "mid_random2.csv"]
    test = L / "manual/follower_logs/mid_random2.csv"
    env = {**os.environ, "PYTHON_JULIACALL_THREADS": str(threads), "JULIA_NUM_THREADS": str(threads)}
    for label, start in (("neutral", None), ("community", str(library_path("sts3215-community")))):
        for run in (1, 2):
            cmd = [sys.executable, "-m", "actuatorid.calibrate", "--out", str(out / f"cli_{label}_{run}"), *[str(p) for p in record], str(test)]
            t0 = time.perf_counter()
            done = subprocess.run(cmd + (["--start", start] if start else []), capture_output=True, text=True, env=env)
            took = time.perf_counter() - t0
            if done.returncode:
                print(done.stdout[-2000:], done.stderr[-2000:])
            print(f"| {label} start, run {run} | {threads} | {took:.0f} s | exit {done.returncode} |", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--out", required=True, help="folder for results.jsonl")
    parser.add_argument("--jobs", type=int, default=3, help="fits at a time, one Julia thread each")
    parser.add_argument("--stock-model", default=None, help="the stock SO-101 MuJoCo model (so101_new_calib.xml), for the stock start")
    parser.add_argument("--table", action="store_true", help="only print the table of OUT/results.jsonl")
    parser.add_argument("--cli", action="store_true", help="only time the whole command, twice per start")
    parser.add_argument("--threads", type=int, default=3, help="with --cli: Julia threads")
    args = parser.parse_args()
    out = Path(args.out)
    if not out.is_file():
        out.mkdir(parents=True, exist_ok=True)
    for arm in POOL:
        assert not {p.name for p in locked(arm)} & {p.name for p in pool(arm)} and len(locked(arm)) == 6
    if args.table:
        table(out)
        raise SystemExit
    if args.cli:
        print("| Command | Threads | Wall time | |\n|---|---|---|---|")
        cli(out, args.threads)
        raise SystemExit
    os.environ.update(PYTHON_JULIACALL_THREADS="1", JULIA_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
    done_file = out / "results.jsonl"
    done = {json.loads(line)["id"] for line in open(done_file)} if done_file.exists() else set()
    if not (out / "library.json").exists():
        rows = library_rows()
        (out / "library.json").write_text(json.dumps({f"{a}/{n}": v for (a, n), v in rows.items()}, indent=1))
    print(open(out / "library.json").read(), flush=True)
    todo = [j for j in jobs(bool(args.stock_model)) if j["id"] not in done]
    print(f"{len(todo)} fits to run, {args.jobs} at a time", flush=True)
    with multiprocessing.get_context("spawn").Pool(args.jobs, initializer=_init, initargs=(args.stock_model,)) as workers, open(done_file, "a") as f:
        for r in workers.imap_unordered(_run, todo):
            f.write(json.dumps(r) + "\n")
            f.flush()
            print(f"{r['id']}: {r['mrad']:.2f} mrad, {r['fit_s']:.0f} s", flush=True)
