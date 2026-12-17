"""Has the arm drifted from a values file fitted earlier? Plain Python, no Julia.

    from actuatorid import drift
    rows = drift.compare(result["joints"], load_values("my_arm.toml"))   # today's fit against last week's file
    print(drift.table(rows))

A change counts as drift only when it is larger than `k` standard errors of today's fit, so a
short log, whose error bars are wide, flags less, and also large enough to matter (`relative`,
`delay`): one fit's error bars are narrow, and alone they flagged unchanged delays in simulation. The earlier file carries no error bars of its
own, so a value it got wrong shows up as drift too.
"""

import math

KEYS = ("kp", "kv", "damping", "friction", "limit", "delay", "armature", "acceleration")


def compare(joints, reference, k=2.0, relative=0.15, delay=0.003):
    """One row per joint and value both sides have: (joint, key, fitted, reference, change %, stderr, drifted).

    `joints` is `fit_arm(...)["joints"]`, `reference` {joint: {key: value}} as `sim.load_values`
    returns it. Change % is None when the reference is 0 (below 1e-9) or either side is not finite. Drifted is
    True or False when today's standard error is finite, None when it is not (no error bar, as for
    the acceleration limit, or a value the log does not pin down). A flag also needs a change above
    `relative` of the reference value, or above `delay` seconds for the delay (3 physics steps of 1 ms).
    """
    rows = []
    for joint in joints:
        theirs = reference.get(joint["name"])
        if theirs is None:
            continue
        for key in KEYS:
            if key not in joint["values"] or key not in theirs:
                continue
            fitted, ref = float(joint["values"][key]), float(theirs[key])
            error = float(joint.get("stderr", {}).get(key, math.nan))
            finite = math.isfinite(fitted) and math.isfinite(ref)
            change = 100 * (fitted - ref) / abs(ref) if finite and abs(ref) > 1e-9 else None  # fits leave unused values near 0
            matters = abs(fitted - ref) > (delay if key == "delay" else relative * abs(ref))
            drifted = abs(fitted - ref) > k * error and matters if finite and math.isfinite(error) else None
            rows.append((joint["name"], key, fitted, ref, change, error, drifted))
    return rows


def table(rows, k=2.0):
    """`compare`'s rows as a markdown table, flagged rows marked DRIFT, unjudged ones '?'."""
    lines = [f"| Joint | Value | Fitted | Compared | Change | Drift (> {k:g} std. errors, and > 15% or 3 ms) |", "|---|---|---|---|---|---|"]
    for name, key, fitted, ref, change, error, drifted in rows:
        mark = "?" if drifted is None else ("DRIFT" if drifted else "")
        pct = "" if change is None else f"{change:+.0f}%"
        lines.append(f"| {name} | {key} | {fitted:.4g} | {ref:.4g} | {pct} | {mark} |")
    flagged = sorted({row[0] for row in rows if row[6]})
    lines.append("\n" + (f"drifted: {', '.join(flagged)}" if flagged else "no drift: no value moved beyond both its error bar and 15% (3 ms for the delay)"))
    return "\n".join(lines)
