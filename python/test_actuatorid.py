"""Fit a real SO-101 log through the Python interface: run with `python python/test_actuatorid.py`."""

from pathlib import Path

import numpy as np

import actuatorid

logs = Path(__file__).parent.parent / "hardware" / "logs"
log = actuatorid.load_log(logs / "so101_wrist_roll_1.csv")
result = actuatorid.fit(log, stiff=True)
assert result["converged"]
assert 0.04 < result["time_constant"] < 0.07, result["time_constant"]
other = actuatorid.load_log(logs / "so101_wrist_roll_2.csv")
predicted = actuatorid.simulate(result, other["t"], other["command"], angle0=other["angle"][0])
error = 1000 * np.sqrt(np.mean((predicted - other["angle"]) ** 2))
assert error < 3, error
print(f"time constant {1000 * result['time_constant']:.1f} ms, unseen log predicted to {error:.2f} mrad")
