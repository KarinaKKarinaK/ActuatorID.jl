"""
    test_signal(; duration = 8.0, rate = 100.0, amplitude = 0.5)

A command that excites a joint well: four steps, then a sine sweep from 0.2 to 3 Hz.
Returns the times in seconds and the commanded angles in radians.

# Examples

```jldoctest
julia> t, command = test_signal(; duration = 2.0);

julia> length(t), t[2]
(201, 0.01)

julia> extrema(command)
(-0.25, 0.5)
```
"""
function test_signal(; duration = 8.0, rate = 100.0, amplitude = 0.5)
    t = collect(0:1/rate:duration)
    half = duration / 2
    levels = (0.0, 1.0, -0.5, 0.5)
    low, high = 0.2, 3.0
    command = map(t) do time
        if time < half
            amplitude * levels[min(4, 1 + floor(Int, 4 * time / half))]
        else
            s = time - half
            amplitude / 2 * sin(2pi * (low * s + (high - low) * s^2 / (2 * half)))
        end
    end
    return t, command
end

"""
    synthetic_log(p; noise = 0.002, rng = Random.default_rng(), kwargs...)

Simulate a joint with known parameters `p` following `test_signal(; kwargs...)` and add
Gaussian noise of `noise` radians to the measured angle. Useful for checking a fit.

# Examples

```jldoctest
julia> using Random

julia> p = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 1.0, limit = 60.0, delay = 0.01);

julia> log = synthetic_log(p; rng = Xoshiro(1));

julia> keys(log), length(log.t)
((:t, :command, :angle), 801)
```
"""
function synthetic_log(p::ServoParams; noise = 0.002, rng = Random.default_rng(), kwargs...)
    t, command = test_signal(; kwargs...)
    angle = simulate(p, t, command) .+ noise .* randn(rng, length(t))
    return (; t, command, angle)
end
