"""Will this policy hold up on the real arm? A check across every model of the arm we have.

    python hardware/check_policy.py path/to/so101_new_calib.xml POLICY.csv|.npz [...]

Runs each policy in MuJoCo in every fit of this SO-101 (with and without the servos'
acceleration limit, from step logs, mixed logs and payload logs) and in the mixed fit with
gains and delays pushed off by plausible amounts. A policy fails if in any of these models it
tracks worse than no policy, or its commands sit at the limit more than 5% of the time,
which on the real arm shows up as oscillation. Prints one line per policy.
"""
import sys
import tempfile
import tomllib
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import learned_policy as lp  # noqa: E402

ACC = 39.0
RESULTS = Path(__file__).parent / "results"


def pushed(name, **scale):
    """The values of results/NAME.toml with some fields scaled, as a temporary file."""
    joints = tomllib.load(open(RESULTS / f"{name}.toml", "rb"))["joint"]
    out = tempfile.NamedTemporaryFile("w", suffix=".toml", delete=False)
    for j in joints:
        out.write("[[joint]]\n" + "".join(f"{k} = {repr(v * scale.get(k, 1)) if isinstance(v, float) else repr(v).replace(chr(39), chr(34))}\n" for k, v in j.items()) + "\n")
    out.close()
    return out.name


MODELS = {
    "mixed": ("so101_calibrated_mixed", None),
    "mixed, ramp": ("so101_calibrated_mixed_ramp", ACC),
    "step fit": ("so101_calibrated", None),
    "payload fit, ramp": ("so101_calibrated_loads_ramp", ACC),
    "mixed ramp, delays +30%": (pushed("so101_calibrated_mixed_ramp", delay=1.3), ACC),
    "mixed ramp, gains -20%": (pushed("so101_calibrated_mixed_ramp", kp=0.8), ACC),
    "mixed ramp, gains +20%": (pushed("so101_calibrated_mixed_ramp", kp=1.2), ACC),
}


def check(sims, weights, seeds=range(100, 103), duration=12.0):
    worst, reason = 0.0, ""
    for label, sim in sims.items():
        runs = [lp.rollout(sim, weights, s, duration) for s in seeds]
        error = 1000 * np.sqrt(np.mean(np.concatenate([a - w for a, w, _ in runs]) ** 2))
        clipped = np.mean(np.concatenate([np.abs(act) >= lp.REACH - 1e-6 for _, _, act in runs]))
        none = 1000 * np.sqrt(np.mean(np.concatenate([a - w for a, w, _ in (lp.rollout(sim, np.zeros_like(weights), s, duration) for s in seeds)]) ** 2))
        if error > none and not reason:
            reason = f"worse than no policy in '{label}' ({error:.0f} against {none:.0f} mrad)"
        if clipped > 0.05 and not reason:
            reason = f"at the limit {100 * clipped:.0f}% of the time in '{label}'"
        worst = max(worst, error)
    return worst, reason


if __name__ == "__main__":
    sims = {label: lp.build(sys.argv[1], str(values) if str(values).endswith(".toml") else values, 0.0, acc) for label, (values, acc) in MODELS.items()}
    for path in sys.argv[2:]:
        weights = np.loadtxt(path, delimiter=",") if path.endswith(".csv") else np.load(path)["weights"]
        worst, reason = check(sims, weights)
        print(f"{'FAIL' if reason else 'pass'}  {Path(path).stem.removeprefix('learned_')}: worst {worst:.1f} mrad{'; ' + reason if reason else ''}", flush=True)
