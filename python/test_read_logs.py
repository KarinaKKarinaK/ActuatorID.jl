"""A CSV log reaches Julia the same from actuatorid-calibrate as from load_log_matrix: run with `python python/test_read_logs.py`.

The leader's ramp pick flipped between "none" and 80 rad/s^2 when read_logs shifted t to start at 0 and
Julia did not: a 1e-5 s shift on two of the 26 logs was enough for the short screen to rank the limits
differently. This log starts at t = 1e-5, so a shift shows.
"""

from pathlib import Path

import numpy as np

from actuatorid.calibrate import read_logs

NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
LOG = Path(__file__).parent.parent / "hardware" / "logs_2026_12_15" / "chirp" / "leader_chirp.csv"

(python,) = read_logs([str(LOG)], NAMES)

from actuatorid.core import jl  # noqa: E402  (starts Julia)

julia = jl.seval("(path, names) -> load_log_matrix(path, collect(String, names))")(str(LOG), NAMES)
assert julia.t[0] > 0, "this test needs a log that does not start at t = 0"
for key in ("t", "commands", "angles"):
    a, b = np.asarray(python[key], dtype=float), np.asarray(getattr(julia, key), dtype=float)
    assert a.shape == b.shape, (key, a.shape, b.shape)
    assert np.array_equal(a, b), f"{key}: Python and Julia read {LOG.name} differently, up to {np.max(np.abs(a - b))}"
print(f"{LOG.name}: t, commands and angles identical from read_logs and load_log_matrix ({len(python['t'])} samples)")
