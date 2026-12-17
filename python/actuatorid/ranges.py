"""Domain randomization ranges from one fit's own error bars. Plain Python, no Julia.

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


def save(ranges, path, k=2.0):
    """Write `ranges` with a header saying how they were made."""
    with open(path, "w") as file:
        file.write(f"# Domain randomization ranges: fitted value -/+ {k:g} standard errors, clamped at 0;\n"
                   f"# {METHOD}.\n"
                   "# Still a little narrow (in simulation 2 standard errors held 88% of true values, 60% with slowly drifting noise),\n"
                   "# and they cover only the noise of these logs, not other days, loads or arms: widen them for that.\n\n")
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
