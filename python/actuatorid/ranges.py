"""Domain randomization ranges from one fit's own error bars, and the spread between logs. Plain Python, no Julia.

    from actuatorid import ranges
    spread = ranges.load("my_arm_ranges.toml")        # written by actuatorid-calibrate
    values = ranges.sample(spread, rng)                # at every reset, for set_values or apply_values

The files have the layout of `export.load_ranges`, so `export.isaaclab(..., ranges=)` and
`export.mjlab(..., ranges=)` read them too.
"""

import tomllib

import numpy as np

from .export import VALUES

METHOD = ("standard errors from the final Jacobian of the fit, with the residual's own autocorrelation "
          "accounted for (Newey-West), since neighbouring samples of a log err alike")


def from_fit(joints, k=2.0):
    """Per joint and value, the fitted value -/+ `k` standard errors, never below 0.

    `joints` is `fit_arm(...)["joints"]`. A value the logs do not pin down (standard error
    `inf`) gets its own size as the error, the smallest error the fit calls unpinned; a
    value that was not fitted (`nan`) gets no width.
    """
    out = {}
    for joint in joints:
        out[joint["name"]] = {}
        for key in VALUES:
            value, error = joint["values"][key], joint["stderr"].get(key, float("nan"))
            if np.isnan(error) or np.isinf(value):
                error = 0.0
            elif np.isinf(error):
                error = abs(value)
            out[joint["name"]][key] = (max(value - k * error, 0.0), value + k * error)
    return out


def from_logs(joints, per_log, k=2.0):
    """`from_fit`, widened to also hold the spread between logs fitted one at a time.

    `per_log` holds one `joints` list per training log, each from a fit of that log alone.
    Per joint and value the range is the union of `from_fit` and the mean of the per-log
    values -/+ `k` sample standard deviations, never below 0. Needs 3 or more logs: with
    two the standard deviation means little.
    """
    if len(per_log) < 3:
        raise ValueError(f"need 3 or more per-log fits, got {len(per_log)}")
    out = from_fit(joints, k)
    for j, joint in enumerate(joints):
        for key in VALUES:
            values = np.array([fits[j]["values"][key] for fits in per_log], float)
            values = values[np.isfinite(values)]
            if len(values) < 3:
                continue
            mean, spread = values.mean(), values.std(ddof=1)
            lo, hi = out[joint["name"]][key]
            out[joint["name"]][key] = (min(lo, max(mean - k * spread, 0.0)), max(hi, mean + k * spread))
    return out


def save(ranges, path, k=2.0, per_log=False):
    """Write `ranges` with a header saying how they were made (`per_log`: by `from_logs`)."""
    with open(path, "w") as file:
        file.write(f"# Domain randomization ranges: fitted value -/+ {k:g} standard errors, clamped at 0;\n"
                   f"# {METHOD}.\n")
        if per_log:
            file.write(f"# Widened to hold the mean -/+ {k:g} standard deviations of the values from each log fitted alone.\n"
                       "# In simulation (4 logs, noise drifting over 0.1 s, values moving 5% from log to log) this held 94% of a new\n"
                       "# log's values, against 76% for the error bars alone, at a median 1.3 times their width.\n"
                       "# They cover the variation between these logs only, not other days, loads or arms: widen them for that.\n\n")
        else:
            file.write("# Narrow: in simulation 2 standard errors held 87% of true values with white noise, and 76% of a new log's\n"
                       "# values with noise drifting over 0.1 s and values moving 5% from log to log. Fit 3 or more logs for\n"
                       "# ranges that also hold the spread between logs, and widen them for other days, loads or arms.\n\n")
        for name, joint in ranges.items():
            file.write(f'[[joint]]\nname = "{name}"\n' + "".join(f"{key} = [{lo:.6g}, {hi:.6g}]\n" for key, (lo, hi) in joint.items()) + "\n")


def load(path):
    """{joint: {value: (low, high)}} from a ranges file."""
    with open(path, "rb") as file:
        return {j["name"]: {k: tuple(v) for k, v in j.items() if k != "name"} for j in tomllib.load(file)["joint"]}


def sample(ranges, rng=None):
    """One set of values, each drawn uniformly from its range: {joint: {value: number}}."""
    rng = rng or np.random.default_rng()
    return {name: {k: float(lo if lo == hi else rng.uniform(lo, hi)) for k, (lo, hi) in joint.items()} for name, joint in ranges.items()}
