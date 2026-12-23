"""ActuatorID (this checkout) fitted as actuatorid-calibrate does it: fit_arm, window 10 s,
40 iterations, acceleration limit chosen on the fitted logs. 5 starts per set. Skips fits already in fits/.
    ACTUATORID_JL_PATH=. SO101_XML=path/to/so101_new_calib.xml python benchmark/sysid_ramp/fit_actuatorid.py"""
import sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "python"))
import numpy as np
from common import SETS, NSTARTS, OUT, REPO, load_log, start_values, write_values
import actuatorid

ARM = REPO / "python/actuatorid/so101.toml"
for name, s in SETS.items():
    logs = [load_log(p) for p in s["train"]]
    for k in range(NSTARTS):
        out = OUT / f"aid_{name}_s{k}.toml"
        if out.exists():
            continue
        start, _ = start_values(k)
        t0 = time.time()
        res = actuatorid.fit_arm(ARM, logs, start, window=10.0, iterations=40, acceleration="fit")
        acc = np.asarray(res["acceleration"], float)
        train = 1000 * float(np.sqrt(np.mean(np.asarray(res["rmse"]) ** 2)))
        write_values(out, [j["values"] for j in res["joints"]], acc, "command", f"train {train:.2f} mrad own sim, {time.time()-t0:.0f} s")
        print(name, k, "limit", acc.tolist(), f"train {train:.2f}", f"{time.time()-t0:.0f} s", flush=True)
