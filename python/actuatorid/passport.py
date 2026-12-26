"""A one-page report of an arm's fitted actuators, to keep, to compare later, or to share.

    actuatorid-passport --port /dev/ttyACM0 --out my_arm                # records about a minute at one pose, fits
    actuatorid-passport --port /dev/ttyACM0 --full --out my_arm         # the three-pose plan, about three minutes
    actuatorid-passport a.csv b.csv c.csv d.csv --out my_arm            # logs recorded before; the last is kept out
    actuatorid-passport --hf-dataset user/repo --units degrees --model so101_new_calib.xml --out their_arm
    actuatorid-passport ... --before last_month_passport.toml           # adds a drift section
    actuatorid-passport ... --share                                     # prints how to contribute the values; uploads nothing

Recording, reading and fitting go through `actuatorid-calibrate` (same flags, same files: my_arm.toml,
my_arm.xml, the Isaac Lab, mjlab and Genesis files, the ranges). On top it writes:

    my_arm_passport.html   one self-contained page: arm, fitted values in plain terms, error on the log kept
                           out against no model, the stock MuJoCo model (--model) and library:sts3215-community,
                           two plots, what each joint's values mean next to 60 public arms, and the export commands
    my_arm_passport.toml   the summary: date, arm, values with their standard errors, held-out errors.
                           actuatorid-drift compares two of them.

The public arms are the own fits of the 60 SO-100/SO-101 datasets of benchmark/results/public_arms.md
(public_arms.toml, made by benchmark/public_spread.py): teleoperation at 30 to 60 fps.
"""

import html
import math
import tomllib
from datetime import date
from pathlib import Path

import numpy as np

from . import ui

PUBLIC = Path(__file__).parent / "public_arms.toml"
VALUES_DATASET = "karinakk/actuatorid-values"
# value, plain name, unit, scale from the values file to the unit
PLAIN = (
    ("kp", "stiffness", "N m/rad", 1.0),
    ("kv", "velocity gain", "N m s/rad", 1.0),
    ("damping", "damping", "N m s/rad", 1.0),
    ("friction", "friction", "N m", 1.0),
    ("limit", "torque limit", "N m", 1.0),
    ("delay", "delay", "ms", 1000.0),
    ("acceleration", "acceleration limit", "rad/s^2", 1.0),
)
COLORS = {"none": "#9aa0a6", "stock": "#e37400", "community": "#9334e6", "fitted": "#1a73e8"}
LABELS = {"none": "no model", "stock": "stock model", "community": "sts3215-community", "fitted": "this arm's fit"}


def load_spread(path=PUBLIC):
    """The public arms' spread: ({joint: {value: [25th, 50th, 75th percentile], "acceleration_arms": count}}, number of arms).

    Example:

        >>> from actuatorid.passport import load_spread
        >>> spread, arms = load_spread()
        >>> arms, len(spread["elbow_flex"]["delay"])
        (60, 3)
    """
    with open(path, "rb") as file:
        data = tomllib.load(file)
    return {j["name"]: j for j in data["joint"]}, data["metadata"]["n_arms"]


def _number(value, key):
    if key == "delay":
        return f"{1000 * value:.0f}" if value >= 0.0095 else f"{1000 * value:.1f}"
    return "0" if abs(value) < 1e-6 else f"{value:.3g}"  # fits leave unused values near 0


def meaning(name, values, spread, arms):
    """Plain sentences on one joint's fit next to the public arms: delay, stiffness and friction against the middle
    half of their fits, and the acceleration limit. `values` is a joint's values ({"delay": 0.023, ...}).

    Example:

        >>> from actuatorid.passport import meaning
        >>> spread = {"elbow_flex": {"delay": [0.010, 0.012, 0.015], "kp": [9.0, 14.0, 17.0], "acceleration_arms": 30}}
        >>> meaning("elbow_flex", {"delay": 0.023, "kp": 15.0}, spread, 60)[:2]
        ['delay 23 ms, higher than the middle half of 60 public arms (10 to 15 ms)', 'stiffness 15 N m/rad, inside the middle half of 60 public arms (9 to 17)']
        >>> meaning("elbow_flex", {"delay": 0.023}, spread, 60)[-1]
        'no acceleration limit found; 30 of 60 public arms have one on this joint'
    """
    theirs = spread.get(name, {})
    out = []
    for key, plain, unit in (("delay", "delay", "ms"), ("kp", "stiffness", "N m/rad"), ("friction", "friction", "N m")):
        if key not in values or key not in theirs:
            continue
        low, _, high = theirs[key]
        where = "higher than" if values[key] > high else "lower than" if values[key] < low else "inside"
        span = f"{_number(low, key)} to {_number(high, key)}" + (" ms" if key == "delay" else "")
        out.append(f"{plain} {_number(values[key], key)} {unit}, {where} the middle half of {arms} public arms ({span})")
    if "acceleration_arms" in theirs:
        chose = f"{theirs['acceleration_arms']} of {arms} public arms have one on this joint"
        limit = values.get("acceleration", math.inf)
        out.append(f"the servo limits its acceleration to {limit:.0f} rad/s^2; {chose}" if math.isfinite(limit)
                   else f"no acceleration limit found; {chose}")
    return out


def band(value, quartiles):
    """"low", "typical" or "high" for `value` against the public arms' [25th, 50th, 75th] percentiles, coloured on a terminal."""
    low, _, high = quartiles
    word = "high" if value > high else "low" if value < low else "typical"
    return ui.style(word, "green" if word == "typical" else "yellow")


def next_to(joints, spread):
    """The fitted stiffness, friction, delay and acceleration limit of each joint as one table, with where each of the
    first three falls among the public arms (low, typical, high). Values the logs do not pin carry a "*".

    Example:

        >>> from actuatorid.passport import next_to
        >>> spread = {"elbow_flex": {"kp": [9.0, 14.0, 17.0], "friction": [0.1, 0.2, 0.3], "delay": [0.010, 0.012, 0.015]}}
        >>> joint = {"name": "elbow_flex", "values": {"kp": 15.0, "friction": 0.5, "delay": 0.023}, "stderr": {"kp": 0.4, "friction": 0.01, "delay": 0.001}}
        >>> print(next_to([joint], spread))
          joint       stiffness  friction  delay  accel limit  vs public arms
                        N m/rad       N m     ms  rad/s^2      stiffness, friction, delay
          ----------  ---------  --------  -----  -----------  --------------------------
          elbow_flex       15.0     0.500     23  none         typical, high, high
    """
    rows, loose, tight = [], False, False
    for joint in joints:
        values, errors, theirs = joint["values"], joint.get("stderr", {}), spread.get(joint["name"], {})
        pinned = {k: math.isfinite(errors.get(k, 0.0)) for k in ("kp", "friction", "delay")}
        loose |= not all(pinned.values())
        tight |= any(pinned.values())
        mark = {k: "" if pinned[k] else "*" for k in pinned}
        cells = [f"{values.get('kp', math.nan):.1f}{mark['kp']}", f"{values.get('friction', math.nan):.3f}{mark['friction']}",
                 _number(values.get("delay", math.nan), "delay") + mark["delay"]]
        limit = values.get("acceleration", math.inf)
        where = [band(values[k], theirs[k]) + mark[k] if k in values and k in theirs else "-" for k in ("kp", "friction", "delay")]
        rows.append([joint["name"], *cells, f"{limit:.0f}" if math.isfinite(limit) else "none", ", ".join(where)])
    table = ui.table(["joint", "stiffness", "friction", "delay", "accel limit", "vs public arms"], rows,
                     units=["", "N m/rad", "N m", "ms", "rad/s^2", "stiffness, friction, delay"])
    if loose and not tight:
        note = ("* none of these values is pinned by these logs (usual for teleoperation data): they fit, but others would"
                " fit as well. For values to rely on, record the routine: actuatorid calibrate --record PORT")
    else:
        note = "* not pinned by these logs: the best fit, but it could move without changing the error"
    return table + ("\n  " + ui.style(note, "dim") if loose else "")


def score(arm, names, joints, acceleration, test, model=None, community=True):
    """Error on the log kept out, mrad RMS per joint, and the simulated angles, for: no model (the command as the angle),
    this arm's fit, library:sts3215-community (`community=True`) and the stock MuJoCo model `model` (a .xml path).

    Example:

        from actuatorid.passport import score

        errors, traces = score(arm, names, result["joints"], acceleration, logs[-1], "so101_new_calib.xml")
        errors["fitted"][2], errors["stock"][2]   # elbow_flex, mrad
    """
    import actuatorid

    t, commands, angles = test["t"], test["commands"], test["angles"]
    traces = {"none": commands, "fitted": actuatorid.simulate_arm(arm, joints, t, commands, angles[0], acceleration=acceleration)}
    if community:
        from .library import get

        library = get("sts3215", "community")
        ramp = [library[n].get("acceleration", math.inf) for n in names]
        traces["community"] = actuatorid.simulate_arm(arm, [library[n] for n in names], t, commands, angles[0], acceleration=ramp)
    if model:
        import mujoco

        from .sim import replay

        traces["stock"] = replay(mujoco.MjModel.from_xml_path(str(model)), names, t, commands, angles[0])
    errors = {k: [1000 * float(e) for e in np.sqrt(np.mean((v - angles) ** 2, axis=0))] for k, v in traces.items()}
    errors["all"] = {k: 1000 * float(np.sqrt(np.mean((v - angles) ** 2))) for k, v in traces.items()}
    return errors, traces


def save_summary(summary, path):
    """Write a passport summary (see `summary`) as TOML; `actuatorid.load_values` and `actuatorid-drift` read it.

    Example:

        >>> import os, tempfile
        >>> from actuatorid.passport import save_summary
        >>> from actuatorid.sim import load_values
        >>> path = os.path.join(tempfile.mkdtemp(), "arm_passport.toml")
        >>> save_summary({"metadata": {"date": "2026-12-24", "arm": "so101"}, "joints": [{"name": "elbow_flex",
        ...     "values": {"kp": 15.0, "delay": 0.023}, "stderr": {"kp": 0.4, "delay": math.inf}, "heldout": {"fitted": 9.1}}]}, path)
        >>> load_values(path)["elbow_flex"]["stderr"]
        {'kp': 0.4, 'delay': inf}
    """
    def value(v):
        return f'"{v}"' if isinstance(v, str) else f"{v:.10g}" if isinstance(v, float) else str(v)

    lines = ["# actuatorid-passport summary: fitted values, their standard errors, error on the log kept out (mrad RMS)", "[metadata]"]
    lines += [f"{k} = {value(v)}" for k, v in summary["metadata"].items()]
    for joint in summary["joints"]:
        lines += ["", "[[joint]]", f'name = "{joint["name"]}"'] + [f"{k} = {value(float(v))}" for k, v in joint["values"].items()]
        for table in ("stderr", "heldout"):
            if joint.get(table):
                lines += [f"[joint.{table}]"] + [f"{k} = {value(float(v))}" for k, v in joint[table].items()]
    Path(path).write_text("\n".join(lines) + "\n")


def bars(errors, names, keys):
    """An SVG bar chart of the held-out error per joint, one bar per entry of `keys` in `errors`.

    Example:

        >>> from actuatorid.passport import bars
        >>> bars({"none": [40.0, 30.0], "fitted": [10.0, 8.0]}, ["elbow_flex", "gripper"], ["none", "fitted"]).count("<rect")
        4
    """
    width, height, left, bottom, top = 900, 240, 50, 40, 10
    high = max(max(errors[k]) for k in keys) or 1.0
    group = (width - left) / len(names)
    bar = group * 0.8 / len(keys)
    out = [f'<svg viewBox="0 0 {width} {height}" role="img" aria-label="error on the log kept out per joint">']
    for share in (0, 0.5, 1):
        y = top + (1 - share) * (height - top - bottom)
        out.append(f'<line x1="{left}" x2="{width}" y1="{y:.1f}" y2="{y:.1f}" class="grid"/>'
                   f'<text x="{left - 6}" y="{y + 4:.1f}" class="tick" text-anchor="end">{share * high:.0f}</text>')
    for i, name in enumerate(names):
        x0 = left + i * group + group * 0.1
        for j, key in enumerate(keys):
            h = errors[key][i] / high * (height - top - bottom)
            out.append(f'<rect x="{x0 + j * bar:.1f}" y="{height - bottom - h:.1f}" width="{bar - 2:.1f}" height="{h:.1f}" '
                       f'fill="{COLORS[key]}"><title>{name}, {LABELS[key]}: {errors[key][i]:.1f} mrad</title></rect>')
        out.append(f'<text x="{x0 + group * 0.4:.1f}" y="{height - bottom + 16}" class="tick" text-anchor="middle">{name}</text>')
    out.append("</svg>")
    return _legend(keys) + "".join(out)


def trace(t, series, width=900, height=240, points=800):
    """An SVG line chart of angles over time; `series` maps a key of COLORS (or "measured") to one column of angles, rad.

    Example:

        >>> import numpy as np
        >>> from actuatorid.passport import trace
        >>> t = np.linspace(0, 10, 2000)
        >>> trace(t, {"measured": np.sin(t), "fitted": np.sin(t - 0.01)}).count("<polyline")
        2
    """
    step = max(1, len(t) // points)
    t = np.asarray(t)[::step]
    series = {k: np.asarray(v)[::step] for k, v in series.items()}
    left, right, top, bottom = 50, 10, 10, 30
    low, high = min(v.min() for v in series.values()), max(v.max() for v in series.values())
    high = high if high > low else low + 1
    x = lambda s: left + (s - t[0]) / (t[-1] - t[0]) * (width - left - right)
    y = lambda v: top + (high - v) / (high - low) * (height - top - bottom)
    out = [f'<svg viewBox="0 0 {width} {height}" role="img" aria-label="angle on the log kept out">']
    for share in (0, 0.5, 1):
        value, time = low + share * (high - low), t[0] + share * (t[-1] - t[0])
        out.append(f'<line x1="{left}" x2="{width - right}" y1="{y(value):.1f}" y2="{y(value):.1f}" class="grid"/>'
                   f'<text x="{left - 6}" y="{y(value) + 4:.1f}" class="tick" text-anchor="end">{value:.2f}</text>'
                   f'<text x="{x(time):.1f}" y="{height - 8}" class="tick" text-anchor="middle">{time:.0f} s</text>')
    for key, values in series.items():
        line = " ".join(f"{x(a):.1f},{y(b):.1f}" for a, b in zip(t, values))
        out.append(f'<polyline points="{line}" fill="none" stroke="{COLORS.get(key, "var(--ink)")}" stroke-width="1.5"/>')
    out.append("</svg>")
    return _legend(list(series)) + "".join(out)


def _legend(keys):
    items = "".join(f'<span><i style="background:{COLORS.get(k, "var(--ink)")}"></i>{LABELS.get(k, k)}</span>' for k in keys)
    return f'<div class="legend">{items}</div>'


def share_steps(path, name):
    """The steps to contribute a passport to the public values dataset through a pull request. Nothing is uploaded here.

    Example:

        >>> from actuatorid.passport import share_steps
        >>> "--create-pr" in share_steps("my_arm_passport.toml", "my_arm")
        True
    """
    file = Path(path).name
    return "\n".join([
        f"To add these values to the public values dataset {VALUES_DATASET} (this command uploads nothing):",
        f"  1. Read {file}. It holds the fitted values, their error bars, the held-out errors and where the logs came from, no logs.",
        "     Edit the source line if you would rather not share it.",
        "  2. Log in to the Hugging Face Hub: hf auth login",
        f"  3. Open a pull request with the file: hf upload {VALUES_DATASET} {file} contributed/{name}_passport.toml "
        f"--repo-type dataset --create-pr --commit-message \"Add {name}\"",
        "  4. In the pull request, say which arm it is (SO-100 or SO-101, leader or follower) and anything changed on it.",
        f"  The pull request is reviewed before it is merged: https://huggingface.co/datasets/{VALUES_DATASET}/discussions",
    ])


def page(summary, errors, traces, test, names, drift_lines=None, share=None):
    """The passport as one self-contained HTML page (a string): no scripts, no files to load.

    Example:

        from actuatorid.passport import page

        Path("my_arm_passport.html").write_text(page(summary, errors, traces, logs[-1], names))
    """
    meta, joints = summary["metadata"], summary["joints"]
    keys = [k for k in ("none", "stock", "community", "fitted") if k in errors]
    head = "".join(f"<th>{plain}, {unit}</th>" for _, plain, unit, _ in PLAIN) + "".join(f"<th>{LABELS[k]}</th>" for k in keys)
    rows = []
    for i, joint in enumerate(joints):
        cells = []
        for key, _, _, scale in PLAIN:
            value, error = joint["values"].get(key, math.inf), joint["stderr"].get(key, math.nan)
            text = ("none" if key == "acceleration" and not math.isfinite(value) else "not pinned" if error == math.inf
                    else f"{scale * value:.3g}")
            bar = f" <small>± {scale * error:.2g}</small>" if math.isfinite(error) else ""
            cells.append(f"<td>{text}{bar}</td>")
        cells += [f"<td>{errors[k][i]:.1f}</td>" for k in keys]
        rows.append(f"<tr><th>{html.escape(joint['name'])}</th>{''.join(cells)}</tr>")
    spread, arms = load_spread()
    notes = "".join(f"<li><b>{html.escape(j['name'])}</b>: " + "; ".join(meaning(j["name"], j["values"], spread, arms)) + ".</li>" for j in joints)
    moved = max(range(len(names)), key=lambda i: np.ptp(test["commands"][:, i]) if names[i] != "gripper" else -1)
    shown = {"measured": test["angles"][:, moved]} | {k: traces[k][:, moved] for k in ("stock", "community", "fitted") if k in traces}
    out, values = html.escape(meta["out"]), html.escape(meta["values"])
    stock = "" if "stock" in errors else "<p class=note>The stock MuJoCo model is not scored: add <code>--model so101_new_calib.xml</code>.</p>"
    best = min((k for k in keys if k != "fitted"), key=lambda k: errors["all"][k])
    total = (f"On the log kept out, this arm's fit leaves {errors['all']['fitted']:.1f} mrad RMS over all joints; "
             + ", ".join(f"{LABELS[k]} {errors['all'][k]:.1f}" for k in keys if k != "fitted")
             + f" ({100 * (1 - errors['all']['fitted'] / errors['all'][best]):.0f}% less than the best of those).")
    drift = "" if drift_lines is None else ("<h2>Since the last passport</h2><pre>" + html.escape("\n".join(drift_lines)) + "</pre>")
    shared = "" if share is None else f"<h2>Share the values</h2><pre>{html.escape(share)}</pre>"
    return f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Actuator passport, {out}</title>
<style>
:root {{ --ink: #202124; --muted: #5f6368; --line: #e0e0e0; --grid: #e8eaed; --bg: #ffffff; --code: #f1f3f4; }}
@media (prefers-color-scheme: dark) {{ :root {{ --ink: #e8eaed; --muted: #9aa0a6; --line: #3c4043; --grid: #303134; --bg: #202124; --code: #303134; }} }}
body {{ font: 15px/1.5 system-ui, sans-serif; max-width: 960px; margin: 2rem auto; padding: 0 16px; color: var(--ink); background: var(--bg); }}
table {{ border-collapse: collapse; width: 100%; font-size: 13px; }} .wide {{ overflow-x: auto; }}
td, th {{ text-align: left; padding: 5px 8px; border-bottom: 1px solid var(--line); white-space: nowrap; }}
small, .note, .tick {{ color: var(--muted); fill: var(--muted); }} .tick {{ font-size: 11px; }} .grid {{ stroke: var(--grid); }}
svg {{ width: 100%; height: auto; }} pre, code {{ background: var(--code); border-radius: 4px; }} pre {{ padding: 10px; overflow-x: auto; }}
.legend span {{ margin-right: 1.2rem; font-size: 13px; }} .legend i {{ display: inline-block; width: 12px; height: 8px; margin-right: 6px; }}
</style></head><body>
<h1>Actuator passport: {out}</h1>
<p>{html.escape(meta["arm"])} arm, {html.escape(meta["servos"])} servos, {html.escape(meta["date"])}. Logs: {html.escape(meta["source"])};
{meta["logs_fitted"]} fitted, 1 kept out ({meta["heldout_seconds"]:.0f} s) and scored.</p>
<p>{total}</p>
<h2>Fitted values</h2>
<div class="wide"><table><tr><th>joint</th>{head}</tr>{"".join(rows)}</table></div>
<p class="note">± is one standard error. The last columns are the error on the log kept out, mrad RMS. Stiffness, gain, damping and
friction are MuJoCo actuator and joint values (kp, kv, damping, frictionloss); the torque limit is the actuator's force range.</p>
<h2>Error on the log kept out</h2>
{bars(errors, names, keys)}
{stock}
<h2>{html.escape(names[moved])} on the log kept out, rad</h2>
{trace(test["t"], shown)}
<h2>What this means</h2>
<ul>{notes}</ul>
<p class="note">The public arms are the own fits of {arms} SO-100/SO-101 LeRobot datasets on the Hugging Face Hub (benchmark/results/public_arms.md):
teleoperation at 30 to 60 fps, where the stiffness of shoulder_lift and elbow_flex is loosely pinned. Logs recorded with
<code>--port</code> run at 200 Hz and pin stiffness better, so a stiffness far above theirs is expected there.</p>
{drift}
<h2>Use the values</h2>
<pre>actuatorid-export isaaclab {values} --dt 0.005 &gt; {out}_actuators.py
actuatorid-export mjlab {values} --dt 0.005 &gt; {out}_mjlab.py
actuatorid-export genesis {values} --dt 0.005 &gt; {out}_genesis.py
python -m actuatorid.sim so101_new_calib.xml {out}_model.xml {values}   # a calibrated copy of a MuJoCo model</pre>
<p class="note">Or in Python: <code>calibrated_model("so101_new_calib.xml", "{values}")</code> from <code>actuatorid.sim</code>.
{out}.xml, {out}_isaaclab.py, {out}_mjlab.py and {out}_genesis.py are already written next to {values}.
Later, <code>actuatorid-drift {out}_passport.toml today_passport.toml</code> says what changed.</p>
{shared}
</body></html>
"""


@ui.command
def main(argv=None):
    """Command line entry point of `actuatorid-passport`: fit through actuatorid-calibrate, then write the passport page
    and summary. Returns 0, or what actuatorid-calibrate returned if it stopped early. Run with `--help` for every option.

    Example:

        actuatorid-passport hardware/logs/so101_arm_*.csv --out my_arm --before old_passport.toml --share
    """
    parser = ui.ArgumentParser(description=__doc__.split("\n")[0], quiet=True, julia=True,
                               epilog="examples:\n"
                                      "  actuatorid passport --hf-dataset user/repo --model so101\n"
                                      "  actuatorid passport a.csv b.csv c.csv d.csv --out my_arm\n"
                                      "  actuatorid passport --port /dev/ttyACM0 --out my_arm --before last_month_passport.toml")
    data = parser.add_argument_group("input (logs, a recording or a Hugging Face dataset)")
    fit = parser.add_argument_group("fit")
    report = parser.add_argument_group("report")
    parser.add_argument("logs", nargs="*", help="LeRobot .parquet files or CSVs, as for actuatorid-calibrate; the last log is kept out and scored")
    data.add_argument("--port", nargs="?", const="", default=None, help="record the logs first from the arm on this serial port (actuatorid-calibrate --record --quick)")
    data.add_argument("--full", action="store_true", help="with --port: the three-pose plan, about three minutes, instead of one pose")
    data.add_argument("--yes", action="store_true", help="with --port, start moving without asking")
    data.add_argument("--servos", choices=["feetech", "dynamixel"], default="feetech", help="with --port: feetech (SO-100, SO-101) or dynamixel (Koch)")
    data.add_argument("--hf-dataset", metavar="REPO", default=None, help="fit a LeRobot dataset on the Hugging Face Hub instead")
    data.add_argument("--episodes", type=int, nargs="+", default=None, help="with --hf-dataset: episodes to use, the last is kept out")
    data.add_argument("--units", choices=["auto", "degrees", "normalized"], default=None, help="for LeRobot files and --hf-dataset (default: auto)")
    data.add_argument("--calibration", choices=["auto", "old", "new"], default=None, help="with --hf-dataset: LeRobot's calibration convention")
    data.add_argument("--range-deg", type=float, nargs="+", default=None, help="for normalized LeRobot files: calibrated range of the joints")
    fit.add_argument("--arm", default=None, help="description of the links: a file, or so101, so100, lekiwi, koch")
    data.add_argument("--lerobot-id", default=None, help="the arm's --robot.id in LeRobot: read its calibration")
    fit.add_argument("--model", default=None, help="the stock MuJoCo model, so101 (downloaded once) or a file such as so101_new_calib.xml: also score it as it is (needs mujoco)")
    report.add_argument("--before", metavar="TOML", default=None, help="an earlier passport or values file: add a drift section")
    report.add_argument("--sigmas", type=float, default=3.0, help="with --before: width of the drift band, in standard errors (default 3)")
    report.add_argument("--share", action="store_true", help="print, and add to the page, the steps to contribute the values to "
                        f"{VALUES_DATASET} by pull request; nothing is uploaded")
    report.add_argument("--out", default=None, help="path of the files to write, without the ending (default: the dataset's name, or my_arm)")
    args = parser.parse_args(argv)
    if args.port == "":
        from .record import port_list

        ui.fail("--port needs the arm's serial port", f"{port_list()}; then: actuatorid passport --port PORT")
    if bool(args.port) + bool(args.logs) + bool(args.hf_dataset) != 1:
        parser.error("give either logs, --port PORT or --hf-dataset REPO")
    if args.full and not args.port:
        parser.error("--full goes with --port")
    if args.before:
        from . import drift

        try:
            before, before_date = drift.load(args.before)
        except (OSError, ValueError, KeyError, tomllib.TOMLDecodeError) as problem:
            ui.fail(f"--before {ui.problem(problem)[0]}" if isinstance(problem, OSError) else f"--before {args.before}: {problem}",
                    "give the my_arm_passport.toml or my_arm.toml of an earlier fit")

    forward = [*args.logs, *(["--out", args.out] if args.out else []), "--servos", args.servos] + (["--quiet"] if args.quiet else []) \
        + (["--verbose"] if args.verbose else [])
    if args.port:
        forward += ["--record", args.port] + ([] if args.full else ["--quick"]) + (["--yes"] if args.yes else [])
    for flag in ("hf_dataset", "units", "calibration", "arm", "lerobot_id"):
        if getattr(args, flag) is not None:
            forward += ["--" + flag.replace("_", "-"), getattr(args, flag)]
    for flag in ("episodes", "range_deg"):
        if getattr(args, flag) is not None:
            forward += ["--" + flag.replace("_", "-"), *map(str, getattr(args, flag))]
    if args.model:
        forward += ["--compare", args.model]
    from . import calibrate

    state = {}
    code = calibrate.main(forward, keep=state)
    if not state:
        return code or 1

    names, joints, acceleration, test = state["names"], state["result"]["joints"], state["acceleration"], state["logs"][-1]
    used = state["args"]
    args.out = used.out
    args.model = used.compare if args.model else None  # so101 is downloaded by calibrate: use its path
    errors, traces = score(used.arm, names, joints, acceleration, test, args.model, community=args.servos == "feetech")
    source = (f"recorded on {args.port}" if args.port else f"Hugging Face dataset {args.hf_dataset}" if args.hf_dataset
              else ", ".join(Path(p).name for p in args.logs))
    meta = {"date": date.today().isoformat(), "out": Path(args.out).name, "values": f"{Path(args.out).name}.toml",
            "arm": Path(used.arm).stem, "servos": "Feetech STS3215" if args.servos == "feetech" else "Dynamixel",
            "source": source, "logs_fitted": len(state["logs"]) - 1, "heldout_seconds": float(test["t"][-1] - test["t"][0])}
    if state.get("calibration"):
        meta["servo_ids"] = "/".join(str(state["calibration"][n]["id"]) for n in names)
    meta |= {f"heldout_{k}": v for k, v in errors["all"].items()}
    summary = {"metadata": meta, "joints": [{"name": j["name"], "values": j["values"], "stderr": j["stderr"],
                                            "heldout": {k: errors[k][i] for k in traces}} for i, j in enumerate(joints)]}
    toml_path, html_path = f"{args.out}_passport.toml", f"{args.out}_passport.html"
    save_summary(summary, toml_path)

    drift_lines = None
    if args.before:
        from . import drift

        rows = drift.compare(joints, before, k=args.sigmas)
        drift_lines = drift.lines(rows, before_date, args.sigmas)
        print(ui.section(f"Drift since {before_date} ({args.before})") + "\n" + "\n".join("  " + line for line in drift_lines))
    share = share_steps(toml_path, Path(args.out).name) if args.share else None
    Path(html_path).write_text(page(summary, errors, traces, test, names, drift_lines, share))
    spread, arms = load_spread()
    print(ui.section(f"Next to {arms} public arms") + "\n" + next_to(joints, spread))
    print(f"  (low, high: outside the middle half of the {arms} public arms, teleoperation at 30 to 60 fps; logs from --port, "
          "at 200 Hz, pin a higher stiffness. The page explains each value.)")
    total = errors["all"]
    against = ", ".join(f"{label} {total[key]:.1f}" for key, label in (("none", "no model"), ("stock", "stock"), ("community", "community")) if key in total)
    print(ui.section("Passport") + "\n" + ui.fields([
        ("held-out error", f"{total['fitted']:.1f} mrad RMS ({against})"),
        ("wrote", f"{html_path} (open it in a browser)\n{toml_path}"),
        ("next", f"actuatorid drift {toml_path} --logs <new logs>   (later: has the arm changed?)")]))
    if share:
        print("\n" + share)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
