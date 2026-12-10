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
# starting values for the optional parameters when they are fitted
const GEAR_START = (deadband = 0.002, backlash = 0.01, load_friction = 0.05,
    profile_acceleration = 40.0, profile_speed = 2.0)   # a low speed limit, so it is felt from the start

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

# Model minus measurement at every sample. A failed simulation gets large finite
# residuals so the optimizer can back off.
function residuals(p, t, command, angle; tol = 1e-7, hold = false)
    failed() = fill(oftype(p.k, 1e3), length(angle))
    all(isfinite, (p.k, p.kv, p.b, p.c, p.delay, p.gravity_sin, p.gravity_cos, p.deadband, p.backlash, p.load_friction)) || return failed()
    model = simulate(p, t, command; angle0 = angle[1], tol, hold)
    model === nothing && return failed()
    return model .- angle
end

# Mean of the squared residuals, used in tests of the gradient.
mean_square_error(p, t, command, angle; tol = 1e-7) = sum(abs2, residuals(p, t, command, angle; tol)) / length(angle)

# Slow to very stiff joints. The torque limit starts where a 0.2 rad error would saturate,
# capped at what small servos can do.
function default_starts()
    return [ServoParams(; k, kv = 0.7 * sqrt(k), b = 0.7 * sqrt(k), c = 0.5, limit = min(0.2 * k, 150.0), delay = 0.01)
            for k in (30.0, 150.0, 600.0, 1500.0, 20000.0)]
end

# Standard errors from a sensitivity matrix (one column per value) and the noise variance.
# Each value is scaled to its own size first. A value the output barely responds to
# gets `Inf` and is left out, so it does not spoil the error bars of the others.
function errors_from(jacobian, q, variance)
    scale = [value == 0 ? 1.0 : abs(value) for value in q]
    scaled = jacobian .* scale'
    strength = [sqrt(sum(abs2, column)) for column in eachcol(scaled)]
    known = findall(>(1e-4 * maximum(strength)), strength)
    errors = fill(Inf, length(q))
    information = scaled[:, known]' * scaled[:, known]
    if all(isfinite, information) && cond(information) < 1e12
        errors[known] .= sqrt.(abs.(diag(inv(information)))) .* scale[known] .* sqrt(variance)
    end
    return errors
end

# Standard errors from the sensitivity of the model to each fitted parameter.
function standard_errors(p, free, t, command, angle; hold = false)
    names = fieldnames(ServoParams)
    index = [findfirst(==(name), names) for name in free]
    q = [getfield(p, name) for name in free]
    function model(q)
        values = [i in index ? q[findfirst(==(i), index)] : getfield(p, names[i]) for i in eachindex(names)]
        return simulate(ServoParams(values...), t, command; angle0 = angle[1], tol = 1e-7, hold)
    end
    jacobian = ForwardDiff.jacobian(model, q)
    variance = sum(abs2, model(q) .- angle) / max(1, length(angle) - length(q))
    errors = errors_from(jacobian, q, variance)
    all_errors = fill(NaN, length(names))
    all_errors[index] .= errors
    return ServoParams(all_errors...)
end

"""
    fit(t, command, angle; gravity = false, free = nothing, fixed = ServoParams(; k = 1.0),
        max_delay = 0.2, starts = default_starts(), iterations = 100, hold = false)

Fit a [`ServoParams`](@ref) model to a log of one joint: times `t` in seconds,
commanded angle and measured angle in radians. The joint should be at rest when
the log starts.

By default the six motor and friction parameters are fitted. Set `gravity = true`
for a joint that carries a gravity load. Pass `free` to choose the fitted parameters
yourself, for example to add `:deadband`, `:backlash`, `:load_friction` or the motion
profile; the others keep their value from `fixed`. The search runs from each of
`starts` and keeps the best result.

Set `hold = true` if every command was kept until the next sample, as a servo keeps
its last target. It is closer to what the motor saw and gives more accurate gains,
at about three times the computing time.
"""
function fit(t, command, angle; gravity = false, free = nothing, fixed = ServoParams(; k = 1.0),
        max_delay = 0.2, starts = default_starts(), iterations = 100, hold = false)
    length(t) == length(command) == length(angle) ||
        throw(ArgumentError("t, command and angle must have the same length"))
    length(t) >= 10 || throw(ArgumentError("need at least 10 samples"))
    issorted(t; lt = <=) || throw(ArgumentError("t must be strictly increasing"))
    free = collect(Symbol, free === nothing ? (gravity ? (MOTOR..., GRAVITY...) : MOTOR) : free)
    all(in(fieldnames(ServoParams)), free) ||
        throw(ArgumentError("free must name fields of ServoParams, got $free"))

    residual(x) = residuals(with_free(fixed, free, x, max_delay), t, command, angle; hold)
    # the searches from the different starting points are independent, so they run
    # side by side when Julia was started with several threads
    searches = map(starts) do start
        x0 = map(free) do name
            value = getfield(start, name)
            haskey(GEAR_START, name) && (value == 0 || !isfinite(value)) && (value = GEAR_START[name])
            encode(name, value, max_delay)
        end
        Threads.@spawn levenberg_marquardt(residual, x0; iterations)
    end
    results = fetch.(searches)
    x, cost, converged = results[argmin([cost for (_, cost, _) in results])]

    p = with_free(fixed, free, x, max_delay)
    return FitResult(p, standard_errors(p, free, t, command, angle; hold), free,
        sqrt(cost / length(angle)), converged)
end
