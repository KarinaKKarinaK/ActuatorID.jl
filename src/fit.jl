"""
Result of [`fit`](@ref).

- `params`: the fitted parameters
- `stderr`: one standard error for each fitted parameter, from the noise left in the fit.
  `Inf` means the log does not pin that parameter down; `NaN` means it was not fitted.
- `free`: names of the parameters that were fitted
- `rmse`: root mean square difference between model and measurement, rad
- `converged`: whether the optimizer reported convergence
"""
struct FitResult
    params::ServoParams{Float64}
    stderr::ServoParams{Float64}
    free::Vector{Symbol}
    rmse::Float64
    converged::Bool
end

const MOTOR = (:k, :kv, :b, :c, :limit, :delay)
const GRAVITY = (:gravity_sin, :gravity_cos)

# The optimizer works on unbounded numbers. Logs keep gains, friction and the torque
# limit positive, a logistic keeps the delay between 0 and max_delay, gravity is free.
function decode(name, x, max_delay)
    name in GRAVITY && return x
    name === :delay && return max_delay / (1 + exp(-x))
    return exp(x)
end

function encode(name, value, max_delay)
    name in GRAVITY && return float(value)
    if name === :delay
        share = clamp(value / max_delay, 1e-4, 1 - 1e-4)
        return log(share / (1 - share))
    end
    return log(max(value, 1e-6))
end

# Parameters with the free ones taken from `x` and the rest from `fixed`.
function with_free(fixed::ServoParams, free, x, max_delay)
    values = map(fieldnames(ServoParams)) do name
        i = findfirst(==(name), free)
        i === nothing ? getfield(fixed, name) : decode(name, x[i], max_delay)
    end
    return ServoParams(values...)
end

# A failed simulation gets a large finite error so the line search can back off.
function mean_square_error(p, t, command, angle; tol = 1e-7)
    failed = oftype(p.k, 1e6)
    all(isfinite, (p.k, p.kv, p.b, p.c, p.delay, p.gravity_sin, p.gravity_cos)) || return failed
    model = simulate(p, t, command; angle0 = angle[1], tol)
    model === nothing && return failed
    error = sum(abs2, model .- angle) / length(angle)
    return isfinite(error) ? error : failed
end

# Slow to fast joints. The torque limit starts where a 0.2 rad error would saturate.
function default_starts()
    return [ServoParams(; k, kv = 0.7 * sqrt(k), b = 0.7 * sqrt(k), c = 0.5, limit = 0.2 * k, delay = 0.01)
            for k in (30.0, 150.0, 600.0, 1500.0)]
end

# Standard errors from the sensitivity of the model to each fitted parameter.
function standard_errors(p, free, t, command, angle)
    names = fieldnames(ServoParams)
    index = [findfirst(==(name), names) for name in free]
    q = [getfield(p, name) for name in free]
    function model(q)
        values = [i in index ? q[findfirst(==(i), index)] : getfield(p, names[i]) for i in eachindex(names)]
        return simulate(ServoParams(values...), t, command; angle0 = angle[1], tol = 1e-7)
    end
    jacobian = ForwardDiff.jacobian(model, q)
    variance = sum(abs2, model(q) .- angle) / max(1, length(angle) - length(q))
    information = jacobian' * jacobian
    # scale each parameter to its own size before judging whether the log pins it down
    scale = [value == 0 ? 1.0 : abs(value) for value in q]
    scaled = information .* (scale * scale')
    errors = if all(isfinite, scaled) && cond(scaled) < 1e10
        sqrt.(abs.(diag(inv(scaled)))) .* scale .* sqrt(variance)
    else
        fill(Inf, length(q))
    end
    all_errors = fill(NaN, length(names))
    all_errors[index] .= errors
    return ServoParams(all_errors...)
end

"""
    fit(t, command, angle; gravity = false, free = nothing, fixed = ServoParams(; k = 1.0),
        max_delay = 0.2, starts = default_starts(), iterations = 500)

Fit a [`ServoParams`](@ref) model to a log of one joint: times `t` in seconds,
commanded angle and measured angle in radians. The joint should be at rest when
the log starts.

By default the six motor and friction parameters are fitted. Set `gravity = true`
for a joint that carries a gravity load. Pass `free` to choose the fitted parameters
yourself; the others keep their value from `fixed`. The search runs from each of
`starts` and keeps the best result.
"""
function fit(t, command, angle; gravity = false, free = nothing, fixed = ServoParams(; k = 1.0),
        max_delay = 0.2, starts = default_starts(), iterations = 500)
    length(t) == length(command) == length(angle) ||
        throw(ArgumentError("t, command and angle must have the same length"))
    length(t) >= 10 || throw(ArgumentError("need at least 10 samples"))
    issorted(t; lt = <=) || throw(ArgumentError("t must be strictly increasing"))
    free = collect(Symbol, free === nothing ? (gravity ? (MOTOR..., GRAVITY...) : MOTOR) : free)
    all(in(fieldnames(ServoParams)), free) ||
        throw(ArgumentError("free must name fields of ServoParams, got $free"))

    loss(x) = mean_square_error(with_free(fixed, free, x, max_delay), t, command, angle)
    gradient!(g, x) = ForwardDiff.gradient!(g, loss, x)
    options = Optim.Options(; iterations)
    results = map(starts) do start
        x0 = [encode(name, getfield(start, name), max_delay) for name in free]
        optimize(loss, gradient!, x0, LBFGS(), options)
    end
    best = argmin(Optim.minimum, results)

    p = with_free(fixed, free, Optim.minimizer(best), max_delay)
    return FitResult(p, standard_errors(p, free, t, command, angle), free,
        sqrt(Optim.minimum(best)), Optim.converged(best))
end
