# name, unit and plain meaning of each parameter, in display order
const PARAMETER_INFO = (
    (:k, "1/s²", "position gain of the motor controller"),
    (:kv, "1/s", "velocity gain of the motor controller"),
    (:b, "1/s", "viscous friction of the joint"),
    (:c, "rad/s²", "Coulomb friction of the joint"),
    (:limit, "rad/s²", "largest acceleration the motor can produce"),
    (:delay, "s", "time from command to motor action"),
    (:gravity_sin, "rad/s²", "gravity load, sine part"),
    (:gravity_cos, "rad/s²", "gravity load, cosine part"),
    (:deadband, "rad", "position error the controller ignores"),
    (:backlash, "rad", "play in the gears"),
    (:load_friction, "", "extra Coulomb friction per unit of motor torque"),
    (:profile_acceleration, "rad/s²", "acceleration limit of the servo's motion profile"),
    (:profile_speed, "rad/s", "speed limit of the servo's motion profile"),
)

function Base.show(io::IO, ::MIME"text/plain", result::FitResult)
    @printf(io, "FitResult: rmse %.5f rad, %s\n", result.rmse, result.converged ? "converged" : "not converged")
    for (name, unit, _) in PARAMETER_INFO
        name in result.free || continue
        @printf(io, "  %-12s %12.5g ± %-10.3g %s\n", name, getfield(result.params, name),
            getfield(result.stderr, name), unit)
    end
end

# One SVG line chart. `series` is a list of (label, color, values) sharing the time axis.
function chart(t, series; width = 900, height = 260, ylabel = "")
    left, right, top, bottom = 78, 15, 12, 30
    low = minimum(minimum(values) for (_, _, values) in series)
    high = maximum(maximum(values) for (_, _, values) in series)
    high == low && (high = low + 1)
    x(time) = left + (time - t[1]) / (t[end] - t[1]) * (width - left - right)
    y(value) = top + (high - value) / (high - low) * (height - top - bottom)
    io = IOBuffer()
    print(io, """<svg viewBox="0 0 $width $height" role="img">""")
    for share in 0:0.25:1
        value = low + share * (high - low)
        @printf(io, """<line x1="%d" x2="%d" y1="%.1f" y2="%.1f" class="grid"/><text x="%d" y="%.1f" class="tick" text-anchor="end">%.3g</text>""",
            left, width - right, y(value), y(value), left - 6, y(value) + 4, value)
        time = t[1] + share * (t[end] - t[1])
        @printf(io, """<text x="%.1f" y="%d" class="tick" text-anchor="middle">%.3g s</text>""", x(time), height - 8, time)
    end
    @printf(io, """<text x="12" y="%d" class="tick" transform="rotate(-90 12 %d)" text-anchor="middle">%s</text>""",
        height ÷ 2, height ÷ 2, ylabel)
    for (_, color, values) in series
        points = join((@sprintf("%.1f,%.1f", x(t[i]), y(values[i])) for i in eachindex(t)), ' ')
        print(io, """<polyline points="$points" fill="none" stroke="$color" stroke-width="1.5"/>""")
    end
    print(io, "</svg>")
    legend = join(("""<span><i style="background:$color"></i>$label</span>""" for (label, color, _) in series), "")
    return """<div class="legend">$legend</div>""" * String(take!(io))
end

"""
    report(path, log, result; title = "Joint fit")

Write a self-contained HTML page that shows the fit: the fitted parameters with
their error bars, the measured and modelled angle over time, and what is left over.
Open it in any browser.

# Examples

```julia
using ActuatorID, Random
p = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 1.0, limit = 60.0, delay = 0.01)
log = synthetic_log(p; rng = Xoshiro(1))
result = fit(log.t, log.command, log.angle)
report("fit.html", log, result)   # returns "fit.html"
```
"""
function report(path, log, result::FitResult; title = "Joint fit")
    model = simulate(result.params, log.t, log.command; angle0 = log.angle[1])
    rows = join((begin
        value, error = getfield(result.params, name), getfield(result.stderr, name)
        note = isinf(error) ? " (not pinned down by this log)" : ""
        @sprintf("<tr><td><code>%s</code></td><td>%.5g</td><td>± %.3g%s</td><td>%s</td><td>%s</td></tr>",
            name, value, error, note, unit, meaning)
    end for (name, unit, meaning) in PARAMETER_INFO if name in result.free), "\n")
    fit_chart = chart(log.t, [("command", "#9aa0a6", log.command), ("measured", "#1a73e8", log.angle),
            ("model", "#d93025", model)]; ylabel = "angle, rad")
    residual_chart = chart(log.t, [("measured minus model", "#1a73e8", log.angle .- model)];
        height = 180, ylabel = "rad")
    html = """
    <!doctype html>
    <html lang="en"><head><meta charset="utf-8"><title>$title</title>
    <style>
    body { font: 15px/1.5 system-ui, sans-serif; max-width: 940px; margin: 2rem auto; padding: 0 1rem; color: #202124; }
    table { border-collapse: collapse; width: 100%; margin: 1rem 0; }
    td, th { text-align: left; padding: 6px 10px; border-bottom: 1px solid #e0e0e0; }
    svg { width: 100%; height: auto; }
    .grid { stroke: #e8eaed; } .tick { font-size: 11px; fill: #5f6368; }
    .legend span { margin-right: 1.2rem; font-size: 13px; }
    .legend i { display: inline-block; width: 12px; height: 3px; margin-right: 6px; vertical-align: middle; }
    .summary { color: #5f6368; }
    </style></head><body>
    <h1>$title</h1>
    <p class="summary">$(length(log.t)) samples over $(@sprintf("%.2f", log.t[end] - log.t[1])) s.
    Error left after the fit: $(@sprintf("%.5f", result.rmse)) rad RMS.
    Optimizer $(result.converged ? "converged" : "did not converge").</p>
    <h2>Fitted parameters</h2>
    <table><tr><th>Name</th><th>Value</th><th>Standard error</th><th>Unit</th><th>Meaning</th></tr>
    $rows</table>
    <p class="summary">All values are divided by the inertia the joint moves.</p>
    <h2>Measured and modelled angle</h2>
    $fit_chart
    <h2>What the model does not explain</h2>
    $residual_chart
    </body></html>
    """
    write(path, html)
    return path
end
