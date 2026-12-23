"""
    drift(before, after; ratio = 1.25, sigmas = 3)

Compare two fits of the same joint, for example one from when the arm was new and
one from today. Returns the parameters that moved by more than the factor `ratio`
and by more than `sigmas` combined standard errors, as `name => (before, after)`.
A joint whose friction or delay has drifted is a joint worth looking at.

# Examples

```julia
using ActuatorID, Random
p = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 1.0, limit = 60.0, delay = 0.01)
log = synthetic_log(p; rng = Xoshiro(1))
result = fit(log.t, log.command, log.angle)
before = result
worn = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 3.0, limit = 60.0, delay = 0.01)
later = synthetic_log(worn; rng = Xoshiro(2))
after = fit(later.t, later.command, later.angle)
drift(before, after)   # [:c => (0.85, 3.06)]: only the Coulomb friction moved
```
"""
function drift(before::FitResult, after::FitResult; ratio = 1.25, sigmas = 3)
    changed = Pair{Symbol,Tuple{Float64,Float64}}[]
    for name in before.free
        name in after.free || continue
        old, new = getfield(before.params, name), getfield(after.params, name)
        spread = hypot(getfield(before.stderr, name), getfield(after.stderr, name))
        isfinite(spread) || continue
        moved = max(abs(old), abs(new)) > ratio * min(abs(old), abs(new))
        if moved && abs(new - old) > sigmas * spread
            push!(changed, name => (old, new))
        end
    end
    return changed
end
