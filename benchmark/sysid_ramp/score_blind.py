"""Score the blind-ramp mujoco.sysid fits next to ActuatorID and sysid with the fixed 40 (ActuatorID.jl/benchmark/sysid_ramp/fits),
all with the repo's one scorer (common.simulate). Start (and A/B variant) picked on TRAIN error only. Half the cores.
Caches replays in score_cache_blind.json.   SO101_XML=... python score_blind.py"""
import json, os, re, sys, tomllib
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "benchmark/sysid_ramp"))
import numpy as np
from common import SETS, NSTARTS, load_log, simulate, rms5

HERE = Path(__file__).resolve().parent
RF, BF = HERE / "fits", HERE / "fits_blind"
CACHE = HERE / "score_cache_blind.json"


def job(arg):
    v, l = arg
    log = load_log(l)
    r, sse, n = rms5(simulate(v, log), log)
    return v, l, r, sse, n


def tools(name):
    return {"ActuatorID": [RF / f"aid_{name}_s{k}.toml" for k in range(NSTARTS)],
            "sysid fixed 40": [RF / f"sys_{name}_s{k}_{v}.toml" for k in range(NSTARTS) for v in "AB"],
            "sysid blind, shared": [BF / f"blind_shared_{name}_s{k}_{v}.toml" for k in range(NSTARTS) for v in "AB"],
            "sysid blind, per joint": [BF / f"blind_joint_{name}_s{k}_{v}.toml" for k in range(NSTARTS) for v in "AB"],
            # outer 1-D screen, start 0: sysid's full fit at none / 20 / 40 / 80, kept by train error
            "sysid outer screen (start 0)": [RF / f"sys_{name}_s0_{v}.toml" for v in "AB"] +
                                            [BF / f"blind_fixed{c}_{name}_s0_{v}.toml" for c in ("20", "80", "none") for v in "AB"]}


def secs(p):
    m = re.search(r"(\d+) s\"", p.read_text()); return int(m.group(1)) if m else 0


def main():
    S = json.loads(CACHE.read_text()) if CACHE.exists() else {}
    key = lambda v, l: f"{v}|{os.path.getmtime(v)}|{l}"
    jobs = []
    for name, s in SETS.items():
        logs = s["train"] + [l for ls in s["test"].values() for l in ls]
        for ps in tools(name).values():
            jobs += [(str(p), str(l)) for p in ps if p.exists() for l in logs if key(str(p), str(l)) not in S]
    with ProcessPoolExecutor(max_workers=int(os.environ.get("AID_WORKERS", max(1, os.cpu_count() // 2)))) as pool:
        for v, l, r, sse, n in pool.map(job, jobs, chunksize=2):
            S[key(v, l)] = (r, sse, n)
    CACHE.write_text(json.dumps(S))
    pooled = lambda v, logs: float(np.sqrt(sum(S[key(str(v), str(l))][1] for l in logs) / sum(S[key(str(v), str(l))][2] for l in logs)))
    rng = np.random.default_rng(0)

    def boot(cl):
        st = [np.concatenate([c[rng.integers(len(c), size=len(c))] for c in (cl[i] for i in rng.integers(len(cl), size=len(cl)))]).mean() for _ in range(10000)]
        return np.percentile(st, [2.5, 97.5])

    rows, detail = [], []
    for name, s in SETS.items():
        tests = [l for ls in s["test"].values() for l in ls]
        best = {}
        for tool, ps in tools(name).items():
            ps = [p for p in ps if p.exists()]
            if not ps:
                continue
            b = min(ps, key=lambda p: pooled(p, s["train"]))
            v = tomllib.load(open(b, "rb"))["joint"]
            # wall time: ActuatorID one file per start; sysid A + B of the chosen start
            t = secs(b) if tool == "ActuatorID" else sum(secs(Path(str(b)[:-6] + f"{x}.toml")) for x in "AB" if Path(str(b)[:-6] + f"{x}.toml").exists())
            allt = [secs(p) for p in ps]
            best[tool] = b
            rows.append((name, tool, len(ps), b.stem, pooled(b, s["train"]), pooled(b, tests),
                         [round(j.get("acceleration", float("inf")), 1) for j in v[:5]], [round(1000 * j["delay"], 1) for j in v[:5]], t, sum(allt)))
        a = best["ActuatorID"]
        for tool in [t for t in best if t != "ActuatorID"]:
            cl = [np.array([S[key(str(a), str(l))][0] - S[key(str(best[tool]), str(l))][0] for l in ls]) for ls in s["test"].values()]
            d = np.concatenate(cl)
            ci = "one log" if len(d) == 1 else "{:+.2f} to {:+.2f}".format(*boot(cl))
            detail.append((name, tool, d.mean(), ci, int((d < 0).sum()), len(d)))
    print("| Set | Tool | fits | best on train | train | test | ramp limit, 5 joints | delay ms, 5 joints | wall s (chosen start) | wall s (all starts) |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    for r in rows:
        print("| {} | {} | {} | {} | {:.2f} | {:.2f} | {} | {} | {} | {} |".format(*r))
    print("\n| Set | vs | ActuatorID - sysid, mean per log | 95% interval (cluster bootstrap) | ActuatorID closer |\n|---|---|---|---|---|")
    for d in detail:
        print("| {} | {} | {:+.2f} | {} | {} of {} |".format(*d))
    print("\n| Set | Fit | train | test | ramp limit, 6 joints |\n|---|---|---|---|---|")
    for name, s in SETS.items():
        tests = [l for ls in s["test"].values() for l in ls]
        for tool in ("sysid blind, shared", "sysid blind, per joint"):
            for p in tools(name)[tool]:
                if p.exists():
                    acc = [round(j["acceleration"], 1) for j in tomllib.load(open(p, "rb"))["joint"]]
                    print(f"| {name} | {p.stem} | {pooled(p, s['train']):.2f} | {pooled(p, tests):.2f} | {acc} |")


if __name__ == "__main__":
    main()
