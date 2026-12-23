# An interactive page: drag a parameter and watch the modelled motion change against
# the measured one. The page carries its own small copy of the joint model in
# JavaScript, so it needs nothing but a browser.

# slider range of each parameter around its fitted value
function slider_range(name, value)
    name in GRAVITY && return (-max(2 * abs(value), 5.0), max(2 * abs(value), 5.0))
    name === :delay && return (0.0, max(3 * value, 0.05))
    name === :deadband && return (0.0, max(3 * value, 0.01))
    name === :load_friction && return (0.0, max(3 * value, 0.3))
    return (0.0, max(3 * value, 1.0))
end

const EXPLORE_NAMES = (:k, :kv, :b, :c, :limit, :delay, :gravity_sin, :gravity_cos, :deadband, :load_friction)

"""
    explore(path, log, result; title = "Joint explorer")

Write a self-contained interactive HTML page for a fit. It shows the measured and
the modelled angle and one slider per parameter; moving a slider re-runs the model
in the browser and updates the curve and the error. Useful for seeing what each
parameter does and how sharply the log pins it down.

The page models gains, torque limit, friction, delay, gravity, deadband and
load-dependent friction. Backlash, a motion profile and learned friction are not
in it; with those the page starts from the nearest model without them.

# Examples

```julia
using ActuatorID, Random
p = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 1.0, limit = 60.0, delay = 0.01)
log = synthetic_log(p; rng = Xoshiro(1))
result = fit(log.t, log.command, log.angle)
explore("explore.html", log, result)   # returns "explore.html"
```
"""
function explore(path, log, result::FitResult; title = "Joint explorer")
    p = result.params
    sliders = join((begin
        value = getfield(p, name)
        shown = isfinite(value) ? value : 1e4
        low, high = slider_range(name, shown)
        unit = only(u for (n, u, _) in PARAMETER_INFO if n === name)
        meaning = only(m for (n, _, m) in PARAMETER_INFO if n === name)
        """<label title="$meaning"><span><code>$name</code> <output id="o_$name"></output> $unit</span>
        <input type="range" id="s_$name" min="$low" max="$high" step="$((high - low) / 1000)" value="$shown" data-fit="$shown"></label>"""
    end for name in EXPLORE_NAMES), "\n")
    numbers(values) = "[" * join((@sprintf("%.6g", v) for v in values), ",") * "]"
    html = """
    <!doctype html>
    <html lang="en"><head><meta charset="utf-8"><title>$title</title>
    <style>
    body { font: 15px/1.5 system-ui, sans-serif; max-width: 1100px; margin: 1.5rem auto; padding: 0 1rem; color: #202124; }
    .layout { display: grid; grid-template-columns: 1fr 300px; gap: 1.5rem; align-items: start; }
    canvas { width: 100%; border: 1px solid #e0e0e0; border-radius: 6px; }
    label { display: block; margin-bottom: .55rem; font-size: 13px; }
    label span { display: flex; justify-content: space-between; }
    input[type=range] { width: 100%; }
    .error { font-size: 22px; font-weight: 600; } .muted { color: #5f6368; font-size: 13px; }
    button { font: inherit; padding: .3rem .8rem; }
    .legend i { display: inline-block; width: 14px; height: 3px; margin: 0 6px 0 14px; vertical-align: middle; }
    </style></head><body>
    <h1>$title</h1>
    <p class="muted">Drag a slider to change a parameter. The red curve is the model run with the values shown;
    the error is its distance from the measurement. All values are relative to the inertia the joint moves.</p>
    <div class="layout"><div>
    <div class="legend muted"><i style="background:#9aa0a6"></i>command<i style="background:#1a73e8"></i>measured<i style="background:#d93025"></i>model</div>
    <canvas id="plot" width="1500" height="700"></canvas>
    <p><span class="error" id="rmse"></span> <span class="muted">RMS error, fitted values gave <span id="fitted"></span></span></p>
    </div><div>
    $sliders
    <button id="reset">Back to the fitted values</button>
    </div></div>
    <script>
    const t = $(numbers(log.t)), command = $(numbers(log.command)), angle = $(numbers(log.angle));
    const names = $(repr(collect(String.(EXPLORE_NAMES))));
    const SMOOTH = $(COULOMB_SMOOTHING);
    const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
    function commandAt(time) {
      if (time <= t[0]) return command[0];
      const last = t.length - 1;
      if (time >= t[last]) return command[last];
      let i = clamp(Math.floor((time - t[0]) / (t[last] - t[0]) * last), 0, last - 1);
      while (t[i] > time) i--; while (t[i + 1] <= time) i++;
      const w = (time - t[i]) / (t[i + 1] - t[i]);
      return (1 - w) * command[i] + w * command[i + 1];
    }
    // the same equation of motion as the Julia package, without backlash and profile
    function rates(p, a, s, time) {
      const error = commandAt(time - p.delay) - a;
      const dead = error - clamp(error, -p.deadband, p.deadband);
      const motor = clamp(p.k * dead - p.kv * s, -p.limit, p.limit);
      const coulomb = p.c + p.load_friction * Math.abs(motor);
      return [s, motor - p.b * s - coulomb * Math.tanh(s / SMOOTH) + p.gravity_sin * Math.sin(a) + p.gravity_cos * Math.cos(a)];
    }
    function simulate(p) {
      const out = new Float64Array(t.length); let a = angle[0], s = 0; out[0] = a;
      for (let i = 0; i < t.length - 1; i++) {
        // enough Runge-Kutta steps per sample for the stiffest term to stay stable
        const stiff = Math.max(Math.sqrt(p.k), p.kv + p.b, p.c / SMOOTH, 1);
        const steps = Math.min(200, Math.max(4, Math.ceil((t[i + 1] - t[i]) * stiff / 0.2)));
        const h = (t[i + 1] - t[i]) / steps; let time = t[i];
        for (let j = 0; j < steps; j++) {
          const k1 = rates(p, a, s, time), k2 = rates(p, a + h / 2 * k1[0], s + h / 2 * k1[1], time + h / 2);
          const k3 = rates(p, a + h / 2 * k2[0], s + h / 2 * k2[1], time + h / 2), k4 = rates(p, a + h * k3[0], s + h * k3[1], time + h);
          a += h / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]); s += h / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]); time += h;
        }
        out[i + 1] = a;
      }
      return out;
    }
    const canvas = document.getElementById("plot"), ctx = canvas.getContext("2d");
    function draw(model) {
      const W = canvas.width, H = canvas.height, L = 70, B = 40;
      let lo = Infinity, hi = -Infinity;
      for (const series of [command, angle]) for (const v of series) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
      const pad = (hi - lo) * 0.08 || 1; lo -= pad; hi += pad;
      const x = (time) => L + (time - t[0]) / (t[t.length - 1] - t[0]) * (W - L - 10);
      const y = (v) => 10 + (hi - v) / (hi - lo) * (H - B - 10);
      ctx.clearRect(0, 0, W, H); ctx.font = "20px system-ui"; ctx.fillStyle = "#5f6368"; ctx.strokeStyle = "#e8eaed"; ctx.lineWidth = 1;
      for (let i = 0; i <= 4; i++) {
        const v = lo + i / 4 * (hi - lo); ctx.beginPath(); ctx.moveTo(L, y(v)); ctx.lineTo(W - 10, y(v)); ctx.stroke();
        ctx.textAlign = "right"; ctx.fillText(v.toFixed(2), L - 8, y(v) + 6);
        const time = t[0] + i / 4 * (t[t.length - 1] - t[0]); ctx.textAlign = "center"; ctx.fillText(time.toFixed(1) + " s", x(time), H - 10);
      }
      const line = (series, color, width) => { ctx.strokeStyle = color; ctx.lineWidth = width; ctx.beginPath();
        for (let i = 0; i < t.length; i++) i ? ctx.lineTo(x(t[i]), y(series[i])) : ctx.moveTo(x(t[i]), y(series[i])); ctx.stroke(); };
      line(command, "#9aa0a6", 2); line(angle, "#1a73e8", 3); line(model, "#d93025", 2.5);
    }
    function current() { const p = {}; for (const n of names) p[n] = +document.getElementById("s_" + n).value; return p; }
    function rms(model) { let sum = 0; for (let i = 0; i < t.length; i++) sum += (model[i] - angle[i]) ** 2; return Math.sqrt(sum / t.length); }
    function update() {
      const p = current(), model = simulate(p);
      for (const n of names) document.getElementById("o_" + n).textContent = (+p[n]).toPrecision(4);
      document.getElementById("rmse").textContent = (1000 * rms(model)).toFixed(2) + " mrad";
      draw(model);
    }
    for (const n of names) document.getElementById("s_" + n).addEventListener("input", update);
    document.getElementById("reset").addEventListener("click", () => { for (const n of names) { const s = document.getElementById("s_" + n); s.value = s.dataset.fit; } update(); });
    update(); document.getElementById("fitted").textContent = document.getElementById("rmse").textContent;
    </script></body></html>
    """
    write(path, html)
    return path
end

"""
    explore_live(log, result; title = "Joint explorer")

A native window with the measured and the modelled angle and one slider per
parameter. Moving a slider re-runs the full Julia model, including backlash and the
motion profile, and updates the curve and the error.

Needs a Makie backend: run `using GLMakie` first, then `display(explore_live(log, result))`.

# Examples

```julia
using ActuatorID, Random
p = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 1.0, limit = 60.0, delay = 0.01)
log = synthetic_log(p; rng = Xoshiro(1))
result = fit(log.t, log.command, log.angle)
using GLMakie
display(explore_live(log, result))   # opens a window with one slider per parameter
```
"""
function explore_live end
