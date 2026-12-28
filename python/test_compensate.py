"""Feedforward compensation from Python and `actuatorid compensate`, in Julia: python test_compensate.py"""

import contextlib
import doctest
import io
import tempfile
from pathlib import Path

import numpy as np

import actuatorid
from actuatorid import arms, cli
from actuatorid import feedforward as command
from actuatorid.sim import acceleration_limits, load_values

assert doctest.testmod(command).failed == 0
values = load_values("library:sts3215-follower")
names, arm = list(values), arms.resolve("so101")[0]
t = np.arange(0, 2.0, 0.01)
path = np.tile([0.0, -0.5, 0.3, 0.0, 0.0, 0.5], (len(t), 1))
path[:, 1] += 0.2 * np.sin(2 * np.pi * t)
path[:, 2] += 0.15 * (t > 1.0)

result = actuatorid.compensate(arm, list(values.values()), t, path, acceleration=acceleration_limits("library:sts3215-follower"), iterations=8)
assert result["commands"].shape == path.shape == result["angles"].shape
assert np.sqrt(np.mean(result["rmse"] ** 2)) < 0.6 * np.sqrt(np.mean(result["raw_rmse"] ** 2)), (result["rmse"], result["raw_rmse"])
assert np.all(result["commands"] <= path.max(axis=0) + 0.2 + 1e-9) and np.all(result["commands"] >= path.min(axis=0) - 0.2 - 1e-9)
again = actuatorid.simulate_arm(arm, list(values.values()), t, result["commands"], angles0=path[0], acceleration=acceleration_limits("library:sts3215-follower"))
assert np.allclose(again, result["angles"], atol=1e-9)

with tempfile.TemporaryDirectory() as folder:
    source, out = Path(folder) / "path.csv", Path(folder) / "commands.csv"
    command.write_commands(source, t, names, path)
    text = io.StringIO()
    with contextlib.redirect_stdout(text), contextlib.redirect_stderr(io.StringIO()):
        code = cli.main(["compensate", str(source), "--values", "library:sts3215-follower", "--out", str(out), "--iterations", "5", "--quiet"])
    assert code == 0, text.getvalue()
    assert "all joints" in text.getvalue() and "compensated" in text.getvalue()
    t_out, written = command.read_path(out, names)
    assert written.shape == path.shape and np.allclose(t_out, t, atol=1e-6)
    # a path without a joint's column is a user error: exit 2, no traceback
    np.savetxt(source, np.column_stack([t, path[:, :2]]), delimiter=",", header="t,command_shoulder_pan,command_shoulder_lift", comments="")
    try:
        with contextlib.redirect_stderr(io.StringIO()) as err:
            cli.main(["compensate", str(source), "--values", "library:sts3215-follower"])
        raise AssertionError("expected exit 2")
    except SystemExit as stop:
        assert stop.code == 2 and "command_elbow_flex" in err.getvalue()
print("ok")
