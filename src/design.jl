# Choosing the test move. How well a log pins down the parameters depends on the
# motion in it, so the motion can be designed for the joint at hand
# (Swevers et al. 1997 do this for whole robots with Fourier series).

"""
    information(p, t, command; free = MOTOR)

How much a log with this command would tell about the parameters `free` of a joint
like `p`: the log-determinant of the information matrix, with every parameter scaled
to its own size (the D-optimality criterion). Larger is better. A difference of 1
means the volume of the joint confidence region shrinks by a factor of about 1.6.

# Examples

```julia
using ActuatorID
p = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 1.0, limit = 60.0, delay = 0.01)
t, command = test_signal()
information(p, t, command)   # -20.3
```
"""
function information(p::ServoParams, t, command; free = MOTOR)
    free = collect(Symbol, free)
    names = fieldnames(ServoParams)
    q = [getfield(p, name) for name in free]
    function model(q)
        values = [(i = findfirst(==(name), free); i === nothing ? getfield(p, name) : q[i]) for name in names]
        return simulate(ServoParams(values...), t, command; tol = 1e-7)
    end
    scaled = ForwardDiff.jacobian(model, q) .* q'
    matrix = scaled' * scaled
    all(isfinite, matrix) || return -Inf
    return logdet(matrix + 1e-12 * I)
end

# A command built from a square wave and a few sine waves, scaled to the amplitude.
# `shape` holds, per wave, a weight, a frequency in Hz and a phase.
function shaped_command(t, shape, amplitude)
    raw = map(t) do time
        total = shape[1] * sign(sin(2pi * shape[2] * time + shape[3]))
        for i in 4:3:length(shape)
            total += shape[i] * sin(2pi * shape[i+1] * time + shape[i+2])
        end
        total
    end
    raw .-= raw[1]                       # start at zero, where the joint rests
    peak = maximum(abs, raw)
    return peak == 0 ? raw : raw .* (amplitude / peak)
end

"""
    design_signal(p; duration = 8.0, rate = 100.0, amplitude = 0.5, waves = 4,
                  trials = 300, free = MOTOR, rng = Random.Xoshiro(0))

Search for a test move that tells the most about a joint like `p`, staying within
`amplitude` radians of the start. The move is a square wave plus `waves` sine waves;
their weights, frequencies and phases are varied at random and the best
[`information`](@ref) is kept. Returns the times, the command and the information.

Use a rough guess of the joint for `p`, for example from a first fit with
[`test_signal`](@ref), then log again with the designed move.

# Examples

```julia
using ActuatorID
p = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 1.0, limit = 60.0, delay = 0.01)
designed = design_signal(p; trials = 20)
designed.information   # -8.2, against -20.3 for test_signal() of the same length
designed.command       # the move to log next, at the times designed.t
```
"""
function design_signal(p::ServoParams; duration = 8.0, rate = 100.0, amplitude = 0.5, waves = 4,
        trials = 300, free = MOTOR, rng = Random.Xoshiro(0))
    t = collect(0:1/rate:duration)
    fastest = min(4.0, rate / 10)
    random_shape() = vcat([rand(rng), 0.1 + 0.9 * rand(rng), 2pi * rand(rng)],
        reduce(vcat, [[rand(rng), fastest * rand(rng), 2pi * rand(rng)] for _ in 1:waves]))
    score(shape) = information(p, t, shaped_command(t, shape, amplitude); free)

    best = random_shape()
    best_score = score(best)
    for trial in 1:trials
        # explore widely first, then refine the best move found so far
        candidate = trial <= trials ÷ 3 ? random_shape() : best .* (1 .+ 0.15 .* randn(rng, length(best)))
        candidate_score = score(candidate)
        if candidate_score > best_score
            best, best_score = candidate, candidate_score
        end
    end
    return (; t, command = shaped_command(t, best, amplitude), information = best_score)
end
