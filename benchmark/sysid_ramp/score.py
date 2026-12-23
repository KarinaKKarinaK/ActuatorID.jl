"""Score every fit in fits/ with one MuJoCo scorer (common.simulate), pick each tool's start by TRAIN error only,
then per-test-log numbers and a cluster (session / pose block) bootstrap of ours minus mujoco.sysid.
Uses half the cores unless AID_WORKERS is set.
    SO101_XML=path/to/so101_new_calib.xml python benchmark/sysid_ramp/score.py > tables.md"""
import os, shutil, sys, tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
import mujoco
import numpy as np
from common import SETS, NSTARTS, OUT, HW, load_log, simulate, rms5


def job(arg):
    values, log = arg
    r, sse, n = rms5(simulate(values, load_log(log)), load_log(log))
    return values, str(log), r, sse, n


def refs():
    """Repo fits as shipped (older26 set), to check this scorer reproduces tool_fits.md (4.6 and 8.0)."""
    out, tmp = {}, Path(tempfile.mkdtemp())
    for tag, f in [("ref_aid_6logs", "so101_fit_6logs"), ("ref_sys_fitdelay_cmd", "so101_sysid_fitdelay_6logs")]:
        dst = tmp / f"{tag}.toml"; shutil.copy(HW / "results" / f"{f}.toml", dst); out[tag] = dst
    txt = (HW / "results/so101_sysid_fitdelay_6logs.toml").read_text()
    (tmp / "ref_sys_fitdelay_out.toml").write_text('[meta]\ndelay_kind = "output"\n\n' + txt); out["ref_sys_fitdelay_out"] = tmp / "ref_sys_fitdelay_out.toml"
    return out


def main():
    R = refs()
    jobs, cand = [], {}
    for name, s in SETS.items():
        aid = [OUT / f"aid_{name}_s{k}.toml" for k in range(NSTARTS)]
        sysA = [OUT / f"sys_{name}_s{k}_A.toml" for k in range(NSTARTS)]
        sysB = [OUT / f"sys_{name}_s{k}_B.toml" for k in range(NSTARTS)]
        cand[name] = dict(aid=[p for p in aid if p.exists()], sysA=[p for p in sysA if p.exists()], sysB=[p for p in sysB if p.exists()])
        tests = [l for ls in s["test"].values() for l in ls]
        for p in sum(cand[name].values(), []):
            jobs += [(str(p), str(l)) for l in s["train"] + tests]
        if name == "older26":
            jobs += [(str(p), str(l)) for p in R.values() for l in tests]
    with ProcessPoolExecutor(max_workers=int(os.environ.get("AID_WORKERS", max(1, os.cpu_count() // 2)))) as pool:
        res = list(pool.map(job, jobs, chunksize=2))
    S = {(v, l): (r, sse, n) for v, l, r, sse, n in res}

    pooled = lambda v, logs: float(np.sqrt(sum(S[(str(v), str(l))][1] for l in logs) / sum(S[(str(v), str(l))][2] for l in logs)))
    rng = np.random.default_rng(0)

    def boot(clusters):  # clusters: list of arrays of per-log differences
        stats = []
        for _ in range(10000):
            pick = [clusters[i] for i in rng.integers(len(clusters), size=len(clusters))]
            stats.append(np.concatenate([c[rng.integers(len(c), size=len(c))] for c in pick]).mean())
        return np.percentile(stats, [2.5, 97.5])

    print(f"Scored in MuJoCo {mujoco.__version__}.\n")
    print("## Per set: test error, five joints, mrad RMS pooled over the set's test logs\n")
    print("Start chosen on train error (no test peeking). Spread = test error over the 5 starts, min to max.\n")
    print("| Set | test logs | ActuatorID 0.16 (best-on-train) | ActuatorID spread | sysid + ramp, best-on-train (variant) | sysid + ramp spread (A and B) | sysid B only (command delay) | ours - sysid, mean per log | 95% interval (cluster bootstrap) | logs ours closer |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    perlog, clusters_all = [], []
    for name, s in SETS.items():
        c = cand[name]
        if not c["aid"] or not (c["sysA"] or c["sysB"]):
            print(f"| {name} | missing fits |"); continue
        tests = [l for ls in s["test"].values() for l in ls]
        best = lambda ps: min(ps, key=lambda p: pooled(p, s["train"]))
        a, sy = best(c["aid"]), best(c["sysA"] + c["sysB"])
        sB = best(c["sysB"]) if c["sysB"] else None
        sa = [pooled(p, tests) for p in c["aid"]]; ss = [pooled(p, tests) for p in c["sysA"] + c["sysB"]]
        cl = []
        for cname, logs in s["test"].items():
            d = []
            for l in logs:
                ra, rs = S[(str(a), str(l))][0], S[(str(sy), str(l))][0]
                d.append(ra - rs); perlog.append((name, cname, Path(l).stem, ra, rs, ra - rs))
            cl.append(np.array(d))
        if name.startswith("follower") or name == "older26":
            clusters_all += cl
        diffs = np.concatenate(cl)
        ci = "n/a (one log)" if len(diffs) == 1 else ("{:+.2f} to {:+.2f}".format(*boot(cl)))
        var = "A, output delay" if "_A" in sy.name else "B, command delay"
        print(f"| {name} | {len(tests)} | {pooled(a, tests):.2f} (start {a.stem[-1]}) | {min(sa):.2f} to {max(sa):.2f} | {pooled(sy, tests):.2f} ({var}, start {sy.stem.split('_s')[-1][0]}) | "
              f"{min(ss):.2f} to {max(ss):.2f} | {(f'{pooled(sB, tests):.2f}' if sB else 'pending')} | {diffs.mean():+.2f} | {ci} | {int((diffs < 0).sum())} of {len(diffs)} |")
    allc = np.concatenate(clusters_all)
    lo, hi = boot(clusters_all)
    print(f"\nAll follower test logs, {len(allc)} logs in {len(clusters_all)} clusters: ours - sysid mean {allc.mean():+.2f} mrad, 95% interval {lo:+.2f} to {hi:+.2f}, ours closer on {int((allc < 0).sum())} of {len(allc)}.")
    print("(Logs that sit in two clusters, day1 and day2 cross-day tests, come from different fits, so each appears once per fit.)\n")

    tests26 = [l for ls in SETS["older26"]["test"].values() for l in ls]
    print("## Scorer check against hardware/results/tool_fits.md (older26 set, repo fits as shipped)\n")
    print("| Fit | here | tool_fits.md |\n|---|---|---|")
    for tag, want in [("ref_aid_6logs", "4.6"), ("ref_sys_fitdelay_cmd", "8.0"), ("ref_sys_fitdelay_out", "not reported")]:
        print(f"| {tag} | {pooled(R[tag], tests26):.2f} | {want} |")

    print("\n## Per test log, five joints, mrad RMS (best-on-train start for each tool)\n")
    print("| Set | Cluster | Log | ActuatorID | sysid + ramp | ours - sysid |\n|---|---|---|---|---|---|")
    for row in perlog:
        print("| {} | {} | {} | {:.2f} | {:.2f} | {:+.2f} |".format(*row))

    print("\n## Every start, train and test error (pooled), mrad\n")
    print("| Set | Fit | train | test |\n|---|---|---|---|")
    for name, s in SETS.items():
        tests = [l for ls in s["test"].values() for l in ls]
        for p in sum(cand[name].values(), []):
            print(f"| {name} | {p.stem} | {pooled(p, s['train']):.2f} | {pooled(p, tests):.2f} |")


if __name__ == "__main__":
    main()
