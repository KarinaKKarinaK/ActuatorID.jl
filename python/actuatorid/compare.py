"""Line up a real log with a simulated run of the same commands, and say per joint how far apart they are and why.
Plain Python, no Julia.

    actuatorid compare real.csv sim.csv                             # two logs: columns t, angle_<joint>, rad
    actuatorid compare real.csv --model my_arm_model.xml            # or replay real.csv's commands in a model first

    from actuatorid.compare import compare, table
    print(table(compare("real.csv", "sim.csv")))

The time offset between the two comes from cross-correlating joint velocities, so a constant
angle offset does not move it. Then per joint: the error before and after lining up, how much
the real joint lags the simulated one, the constant offset (a joint zero that differs between
the arm's calibration and the model), and the gain of real against simulated motion (-1 is a
flipped sign, 0.5 a unit or gear mistake).
"""

import numpy as np

from . import ui

ZERO = 0.05  # rad: an offset larger than this, and larger than what is left once it is removed, is a zero error
SCALE = (0.8, 1.25)  # gain outside this is a scale mismatch
STILL = 0.01  # rad: a joint whose standard deviation is below this did not move enough to judge gain, lag or sign


def read(path, names=None):
    """{"t", "angles", "names"} (and "commands" when every joint has one) from a CSV with columns t and angle_<joint>
    (and command_<joint>), radians. `names` picks the joints (default: every angle_ column).

    Example:

        >>> import os, tempfile
        >>> from actuatorid.compare import read
        >>> path = os.path.join(tempfile.mkdtemp(), "log.csv")
        >>> _ = open(path, "w").write("t,command_elbow,angle_elbow\\n0,0.1,0.0\\n0.01,0.1,0.05\\n")
        >>> log = read(path)
        >>> log["names"], log["angles"].shape, "commands" in log
        (['elbow'], (2, 1), True)
    """
    data = np.genfromtxt(path, delimiter=",", names=True, ndmin=1)
    names = list(names or [c[len("angle_"):] for c in data.dtype.names if c.startswith("angle_")])
    missing = [f"angle_{n}" for n in names if f"angle_{n}" not in data.dtype.names]
    if "t" not in data.dtype.names or missing or not names:
        raise ValueError(f"{path}: needs columns t and angle_<joint>" + (f"; missing {', '.join(missing)}" if missing else ""))
    log = {"t": np.asarray(data["t"], float), "angles": np.column_stack([data[f"angle_{n}"] for n in names]), "names": names}
    if all(f"command_{n}" in data.dtype.names for n in names):
        log["commands"] = np.column_stack([data[f"command_{n}"] for n in names])
    return log


def _lag(a, b, most):
    """Steps (with a parabola through the peak) by which `a` lags `b`, and the peak's normalised |correlation|, per column."""
    a, b = a - a.mean(0), b - b.mean(0)
    n = len(a)
    shifts = np.arange(-most, most + 1)
    score = np.zeros((len(shifts), a.shape[1]))
    y = b[most: n - most]  # the same simulated samples at every shift, so the overlap does not favour one
    for k, s in enumerate(shifts):
        x = a[most + s: n - most + s]
        norm = np.sqrt((x * x).sum(0) * (y * y).sum(0))
        score[k] = np.abs((x * y).sum(0)) / np.where(norm > 0, norm, np.inf)
    return shifts, score


def _peak(shifts, score):
    k = int(np.argmax(score))
    if 0 < k < len(score) - 1:
        left, mid, right = score[k - 1], score[k], score[k + 1]
        bend = left - 2 * mid + right
        return shifts[k] + (0.5 * (left - right) / bend if bend < 0 else 0.0), score[k]
    return float(shifts[k]), score[k]


def compare(real, sim, names=None, most_lag=0.5, zero=ZERO):
    """How a simulated run differs from a real log of the same commands, per joint.

    `real` and `sim` are CSV paths (see `read`) or dicts with "t" (s) and "angles" (one column
    per joint, rad; "names" too, or pass `names`). Both are put on the real log's sample times.
    The time offset is the shift, up to `most_lag` s, that best lines up the joint velocities of
    the two; positive means the real arm moves after the simulation. Returns {"lag", "names", "rows"}
    with one row per joint: `rms_raw` (as given) and `rms` (lined up), rad; `lag`, that joint's
    own offset, s; `offset`, the median of real minus simulated angle once lined up (with the
    sign flipped back if the gain is negative), rad; `gain`, the slope of real against simulated
    angle (nan for a joint that barely moved); `flags`, plain words for a likely zero error,
    flipped sign or scale mismatch. A zero error is flagged when the offset is over `zero` rad
    and larger than the error left once it is removed.

    Example:

        >>> import numpy as np
        >>> from actuatorid.compare import compare
        >>> t = np.arange(0, 4, 0.01)
        >>> move = np.column_stack([np.sin(2 * t), 0.5 * np.sin(3 * t), np.cos(t)])
        >>> sim = {"t": t, "angles": move, "names": ["pan", "lift", "elbow"]}
        >>> late = np.column_stack([np.interp(t - 0.03, t, m) for m in move.T])   # the real arm lags 30 ms
        >>> real = {"t": t, "angles": late * [1, -1, 1] + [0, 0, 0.1]}           # lift flipped, elbow zero 0.1 rad off
        >>> out = compare(real, sim)
        >>> round(out["lag"], 2)                                            # s
        0.03
        >>> [(r["joint"], r["flags"]) for r in out["rows"]]
        [('pan', []), ('lift', ['sign flipped']), ('elbow', ['zero off by +5.7 deg'])]
    """
    real = read(real, names) if not isinstance(real, dict) else real
    sim = read(sim, names) if not isinstance(sim, dict) else sim
    names = list(names or real.get("names") or sim.get("names") or [])
    if sim.get("names") and real.get("names") and list(sim["names"]) != list(real["names"]):
        pick = [list(sim["names"]).index(n) for n in names]
        sim = {**sim, "angles": np.asarray(sim["angles"])[:, pick]}
    t, a = np.asarray(real["t"], float), np.asarray(real["angles"], float)
    ts, s_angles = np.asarray(sim["t"], float), np.asarray(sim["angles"], float)
    if a.shape[1] != s_angles.shape[1] or (names and len(names) != a.shape[1]):
        raise ValueError(f"the logs have {a.shape[1]} and {s_angles.shape[1]} joints, names {len(names)}")
    names = names or [f"joint_{i}" for i in range(a.shape[1])]
    dt = float(np.median(np.diff(t)))
    grid = np.arange(max(t[0], ts[0]), min(t[-1], ts[-1]) + dt / 2, dt)
    if len(grid) < 10:
        raise ValueError("the two logs overlap by fewer than 10 samples")
    on = lambda times, values, at: np.column_stack([np.interp(at, times, values[:, j]) for j in range(values.shape[1])])  # noqa: E731
    r, s = on(t, a, grid), on(ts, s_angles, grid)
    most = max(1, min(int(round(most_lag / dt)), len(grid) // 3))
    shifts, score = _lag(np.gradient(r, axis=0), np.gradient(s, axis=0), most)
    moving = (r.std(0) > STILL) & (s.std(0) > STILL)
    total = score[:, moving].sum(1) if moving.any() else score.sum(1)
    lag = _peak(shifts, total)[0] * dt
    keep = (grid - lag >= ts[0]) & (grid - lag <= ts[-1])
    lined = on(ts, s_angles, grid[keep] - lag)
    rows = []
    for j, name in enumerate(names):
        x, y = lined[:, j], r[keep, j]
        row = {"joint": name, "rms_raw": float(np.sqrt(np.mean((y - s[keep, j]) ** 2))), "rms": float(np.sqrt(np.mean((y - x) ** 2))),
               "lag": float(_peak(shifts, score[:, j])[0] * dt) if moving[j] else float("nan"), "gain": float("nan"), "flags": []}
        sign = 1.0
        if moving[j]:
            row["gain"] = float(np.cov(x, y)[0, 1] / np.var(x, ddof=1))
            if row["gain"] < -0.5:
                sign = -1.0
                row["flags"].append("sign flipped")
            elif not SCALE[0] <= row["gain"] <= SCALE[1]:
                row["flags"].append(f"scale x{row['gain']:.2f}")
        row["offset"] = float(np.median(y - sign * x))
        left = float(np.sqrt(np.mean((y - sign * x - row["offset"]) ** 2)))
        if abs(row["offset"]) > zero and abs(row["offset"]) > left:
            row["flags"].append(f"zero off by {np.degrees(row['offset']):+.1f} deg")
        rows.append(row)
    return {"lag": float(lag), "names": names, "rows": rows}


def replay_servos(model, values, names, t, commands, angles0):
    """Joint angles at the times `t` of `model` driven through `Servos(model, values, names)`, from `angles0` at rest:
    the fitted values with their delay, firmware ramp and load-dependent gain, as `compare --model --values` runs it.

    Example:

        angles = replay_servos(mujoco.MjModel.from_xml_path("so101_new_calib.xml"), "my_arm.toml", names, t, commands, angles0)
    """
    import mujoco

    from .sim import Servos, motors

    servos = Servos(model, values, names)
    address, _ = motors(model, names)
    data = mujoco.MjData(model)
    data.qpos[address] = angles0
    mujoco.mj_forward(model, data)
    servos.reset(data)
    t, commands = np.asarray(t, dtype=float) - t[0], np.asarray(commands, dtype=float)
    out, sample, h = np.zeros((len(t), len(names))), 0, model.opt.timestep
    for step in range(int(t[-1] / h) + 2):
        while sample < len(t) and t[sample] <= step * h + 1e-9:
            out[sample] = data.qpos[address]
            sample += 1
        servos(data, commands[max(sample - 1, 0)])
        mujoco.mj_step(model, data)
    return out


def table(result):
    """`compare`'s result as a table in mrad, ms and degrees, and a closing line.

    Example:

        >>> from actuatorid.compare import table
        >>> row = {"joint": "elbow", "rms_raw": 0.12, "rms": 0.1, "lag": 0.03, "offset": 0.1, "gain": 1.0, "flags": ["zero off by +5.7 deg"]}
        >>> print(table({"lag": 0.03, "rows": [row]}))
          joint  error  lined up  lag  offset  gain  likely cause
                  mrad      mrad   ms     deg
          -----  -----  --------  ---  ------  ----  --------------------
          elbow    120       100   30    +5.7  1.00  zero off by +5.7 deg
        <BLANKLINE>
        the real arm lags the simulation by 30 ms overall; check: elbow
    """
    body = [[r["joint"], f"{r['rms_raw'] * 1000:.0f}", f"{r['rms'] * 1000:.0f}", "" if np.isnan(r["lag"]) else f"{r['lag'] * 1000:.0f}",
             f"{np.degrees(r['offset']):+.1f}", "" if np.isnan(r["gain"]) else f"{r['gain']:.2f}", ", ".join(r["flags"])] for r in result["rows"]]
    text = ui.table(["joint", "error", "lined up", "lag", "offset", "gain", "likely cause"], body, units=["", "mrad", "mrad", "ms", "deg", "", ""])
    flagged = [r["joint"] for r in result["rows"] if r["flags"]]
    end = f"the real arm lags the simulation by {result['lag'] * 1000:.0f} ms overall" + (f"; check: {', '.join(flagged)}" if flagged else "; no zero, sign or scale error found")
    return text + "\n\n" + end


@ui.command
def main(argv=None):
    """Command line entry point of `actuatorid compare`: line up a real log with a simulated one and print the table.
    Returns 1 if a joint is flagged, else 0.

    Example:

        actuatorid compare real.csv sim.csv
        actuatorid compare real.csv --model my_arm_model.xml              # replays real.csv's commands in the model
        actuatorid compare real.csv --model so101_new_calib.xml --values my_arm.toml
    """
    parser = ui.ArgumentParser(description="Line up a real log with a simulated run of the same commands: per joint error, lag, zero offset and gain. "
                                           "Exits 1 if a joint looks off by a zero, sign or scale error.", quiet=True,
                               epilog="examples:\n  actuatorid compare real.csv sim.csv\n  actuatorid compare real.csv --model my_arm_model.xml\n"
                                      "  actuatorid compare real.csv --model so101_new_calib.xml --values my_arm.toml")
    parser.add_argument("real", help="the real log: CSV with columns t, angle_<joint> (and command_<joint> for --model), rad")
    parser.add_argument("sim", nargs="?", default=None, help="the simulated log, same columns; or give --model")
    parser.add_argument("--model", default=None, help="MuJoCo model: replay the real log's commands in it instead of reading a simulated log")
    parser.add_argument("--values", default=None, help="with --model: fitted values to put into the model first (a values file or preset)")
    parser.add_argument("--joints", nargs="+", default=None, help="joints to compare (default: every angle_ column of the real log)")
    parser.add_argument("--most-lag", type=float, default=0.5, help="largest time offset to look for, s (default 0.5)")
    args = parser.parse_args(argv)
    if (args.sim is None) == (args.model is None):
        parser.error("give a simulated log or --model (one of them)")
    if args.values and not args.model:
        parser.error("--values goes with --model")
    real = read(args.real, args.joints)
    if args.model:
        import mujoco

        from .sim import replay

        if "commands" not in real:
            parser.error(f"{args.real}: --model needs a command_<joint> column for every joint")
        if args.values:  # the fitted servos as a policy would meet them: values, delay, firmware ramp and load gain
            angles = replay_servos(mujoco.MjModel.from_xml_path(args.model), args.values, real["names"], real["t"], real["commands"],
                                   real["angles"][0])
        else:
            angles = replay(mujoco.MjModel.from_xml_path(args.model), real["names"], real["t"], real["commands"], real["angles"][0])
        sim = {"t": real["t"], "angles": angles, "names": real["names"]}
    else:
        sim = read(args.sim, real["names"])
    result = compare(real, sim, real["names"], most_lag=args.most_lag)
    print(table(result))
    return 1 if any(r["flags"] for r in result["rows"]) else 0


if __name__ == "__main__":
    raise SystemExit(main())
