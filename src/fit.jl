"""
Result of [`fit`](@ref).

- `params`: the fitted parameters
- `stderr`: one standard error for each fitted parameter, from the noise left in the fit.
  `Inf` means the log does not pin that parameter down; `NaN` means it was not fitted.
- `free`: names of the parameters that were fitted
- `rmse`: root mean square difference between model and measurement, rad
- `converged`: whether the optimizer reported convergence

# Examples

```julia
using ActuatorID, Random
p = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 1.0, limit = 60.0, delay = 0.01)
log = synthetic_log(p; rng = Xoshiro(1))
result = fit(log.t, log.command, log.angle)
result.params.k      # 408.2, the true value is 400
result.rmse          # 0.002 rad, the noise synthetic_log added
result.free          # [:k, :kv, :b, :c, :limit, :delay]
result.converged     # true
```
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

# Residuals of several logs of the same joint, one after the other.
function residuals(p, logs::AbstractVector; hold = false)
    return reduce(vcat, [residuals(p, log.t, log.command, log.angle; hold) for log in logs])
end

# Mean of the squared residuals, used in tests of the gradient.
mean_square_error(p, t, command, angle; tol = 1e-7) = sum(abs2, residuals(p, t, command, angle; tol)) / length(angle)

# Slow to very stiff joints. The torque limit starts where a 0.2 rad error would saturate,
# capped at what small servos can do.
function default_starts()
    return [ServoParams(; k, kv = 0.7 * sqrt(k), b = 0.7 * sqrt(k), c = 0.5, limit = min(0.2 * k, 150.0), delay = 0.01)
            for k in (30.0, 150.0, 600.0, 1500.0, 20000.0)]
end

# Number of samples over which the residual stays correlated with itself: the first
# lag at which its autocorrelation has dropped below 0.1, at most a fifth of the log.
function correlation_length(residual)
    n = length(residual)
    centred = residual .- sum(residual) / n
    spread = sum(abs2, centred)
    spread == 0 && return 0
    for lag in 1:max(1, n ÷ 5)
        sum(@view(centred[1:n-lag]) .* @view(centred[lag+1:n])) / spread < 0.1 && return lag - 1
    end
    return n ÷ 5
end

# Standard errors from a sensitivity matrix (one column per value) and the residual.
# Each value is scaled to its own size first. A value the output barely responds to
# gets `Inf` and is left out, so it does not spoil the error bars of the others.
#
# The textbook formula assumes every sample errs independently. Residuals of a fit
# to an encoder signal do not: rounding and whatever the model misses make
# neighbouring samples err alike, and the textbook error bars come out too narrow.
# With `robust = true` the correlation is measured from the residual and accounted
# for (Newey and West 1987).
#
# `pinned` marks values that sit at a bound of the fit (a delay at zero): they get `Inf`
# and are held fixed for the others. A combination of values the log cannot tell apart
# (kv and damping of a joint whose torque limit is never reached: only their sum shows)
# makes the information matrix singular. Every value with a weight of at least 0.1 in a
# direction whose eigenvalue is below 1e-12 of the largest is then unidentifiable: it gets
# `Inf` and is left out, until the rest has a condition number below 1e12.
function errors_from(jacobian, q, residual; robust = true, pinned = falses(length(q)))
    scale = [value == 0 ? 1.0 : abs(value) for value in q]
    scaled = jacobian .* scale'
    strength = [sqrt(sum(abs2, column)) for column in eachcol(scaled)]
    # a value whose sensitivity is not finite gets no error bar; it must not take the others with it
    usable = [isfinite(strength[i]) && !pinned[i] for i in eachindex(q)]
    errors = fill(Inf, length(q))
    any(usable) || return errors
    strongest = maximum(strength[usable])
    known = findall(i -> usable[i] && strength[i] > 1e-4 * strongest, eachindex(q))
    information = scaled[:, known]' * scaled[:, known]
    while !isempty(known) && cond(information) >= 1e12
        values, vectors = eigen(Symmetric(information))
        weak = values .<= 1e-12 * maximum(values)
        keep = vec(maximum(abs.(vectors[:, weak]); dims = 2, init = 0.0) .< 0.1)
        all(keep) && (keep[argmax(abs.(vectors[:, 1]))] = false)  # always drop at least one
        known = known[keep]
        information = information[keep, keep]
    end
    isempty(known) && return errors
    sensitive = scaled[:, known]
    bread = inv(information)
    n = length(residual)
    if robust
        score = sensitive .* residual
        meat = score' * score
        lags = correlation_length(residual)
        for lag in 1:lags
            cross = @view(score[1:n-lag, :])' * @view(score[lag+1:n, :])
            meat += (1 - lag / (lags + 1)) .* (cross + cross')
        end
        covariance = bread * meat * bread
    else
        covariance = bread .* (sum(abs2, residual) / max(1, n - length(q)))
    end
    errors[known] .= sqrt.(abs.(diag(covariance))) .* scale[known]
    # an error bar as large as the value itself means the log does not pin the value down
    for i in known
        (isfinite(errors[i]) && (q[i] == 0 || errors[i] < abs(q[i]))) || (errors[i] = Inf)
    end
    return errors
end

# A servo with a stiff controller of its own follows a new target like a first order
# lag with the time constant kv / k. Its position log does not hold k and kv
# separately, so k is fixed at a large value and kv carries the time constant.
const STIFF_GAIN = 1e5
const STIFF = (:kv, :b, :c, :limit, :delay, :deadband, :profile_acceleration, :profile_speed)

# Starting points for a stiff servo: time constant, acceleration limit, delay and top speed.
function stiff_starts()
    return vec([ServoParams(; k = STIFF_GAIN, kv = STIFF_GAIN * lag, c = 3.0, limit, delay, deadband = 0.002,
                    profile_acceleration = 40.0, profile_speed)
                for lag in (0.02, 0.055), limit in (20.0, 100.0), delay in (0.01, 0.03), profile_speed in (3.5, 8.0)])
end

"""
    time_constant(result)

Time constant in seconds with which the fitted joint follows a new target, `kv / k`,
and its standard error. This is what a fit with `stiff = true` measures.

# Examples

```julia
using ActuatorID, Random
p = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 1.0, limit = 60.0, delay = 0.01)
log = synthetic_log(p; rng = Xoshiro(1))
result = fit(log.t, log.command, log.angle)
time_constant(result)   # (0.075, 0.0008): 75 ms, standard error 0.8 ms
```
"""
time_constant(result::FitResult) = (result.params.kv / result.params.k, result.stderr.kv / result.params.k)

# Standard errors from the sensitivity of the model to each fitted parameter.
function standard_errors(p, free, logs::AbstractVector; hold = false, robust = true)
    names = fieldnames(ServoParams)
    index = [findfirst(==(name), names) for name in free]
    q = [getfield(p, name) for name in free]
    function miss(q)
        values = [i in index ? q[findfirst(==(i), index)] : getfield(p, names[i]) for i in eachindex(names)]
        return residuals(ServoParams(values...), logs; hold)
    end
    errors = errors_from(ForwardDiff.jacobian(miss, q), q, miss(q); robust)
    all_errors = fill(NaN, length(names))
    all_errors[index] .= errors
    return ServoParams(all_errors...)
end

function standard_errors(p, free, t, command, angle; hold = false, robust = true)
    return standard_errors(p, free, [(; t, command, angle)]; hold, robust)
end

"""
    fit(t, command, angle; gravity = false, stiff = false, free = nothing, fixed = ServoParams(; k = 1.0),
        max_delay = 0.2, starts = default_starts(), iterations = 100, hold = false)
    fit(logs; ...)

Fit a [`ServoParams`](@ref) model to a log of one joint: times `t` in seconds,
commanded angle and measured angle in radians. The joint should be at rest when
the log starts.

Several logs of the same joint can be fitted together: pass a vector of logs, each
with the fields `t`, `command` and `angle` as [`load_log`](@ref) returns them. Logs
with different moves pin down more: fast steps for the gains and the torque limit,
slow moves for friction.

By default the six motor and friction parameters are fitted. Set `gravity = true`
for a joint that carries a gravity load. Pass `free` to choose the fitted parameters
yourself, for example to add `:deadband`, `:backlash`, `:load_friction` or the motion
profile; the others keep their value from `fixed`. The search runs from each of
`starts` and keeps the best result.

Set `stiff = true` for a servo with its own stiff position controller, such as the
Feetech and Dynamixel servos of hobby arms. The fit then measures what a position log
of such a servo holds: the time constant of its response ([`time_constant`](@ref)),
acceleration limit, top speed, delay and deadband.

Set `hold = true` if every command was kept until the next sample, as a servo keeps
its last target. It is closer to what the motor saw and gives more accurate gains,
at about three times the computing time.

# Examples

```julia
using ActuatorID, Random
p = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 1.0, limit = 60.0, delay = 0.01)
log = synthetic_log(p; rng = Xoshiro(1))
result = fit(log.t, log.command, log.angle)
result.params.k       # 408.2 (true: 400)
result.params.delay   # 0.01 (true: 0.01)

# a hobby servo, two logs of the same joint fitted together
servo = fit([load_log("steps.csv"), load_log("slow.csv")]; stiff = true, hold = true)
```
"""
function fit(t, command, angle; kwargs...)
    return fit([(; t, command, angle)]; kwargs...)
end

function fit(logs::AbstractVector; gravity = false, stiff = false, free = nothing,
        fixed = ServoParams(; k = stiff ? STIFF_GAIN : 1.0), max_delay = 0.2,
        starts = stiff ? stiff_starts() : default_starts(), iterations = 100, hold = false)
    isempty(logs) && throw(ArgumentError("need at least one log"))
    stiff && free === nothing && (free = gravity ? (STIFF..., GRAVITY...) : STIFF)
    for log in logs
        length(log.t) == length(log.command) == length(log.angle) ||
            throw(ArgumentError("t, command and angle must have the same length"))
        length(log.t) >= 10 || throw(ArgumentError("need at least 10 samples"))
        issorted(log.t; lt = <=) || throw(ArgumentError("t must be strictly increasing"))
    end
    free = collect(Symbol, free === nothing ? (gravity ? (MOTOR..., GRAVITY...) : MOTOR) : free)
    all(in(fieldnames(ServoParams)), free) ||
        throw(ArgumentError("free must name fields of ServoParams, got $free"))

    residual(x) = residuals(with_free(fixed, free, x, max_delay), logs; hold)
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
    samples = sum(length(log.t) for log in logs)
    return FitResult(p, standard_errors(p, free, logs; hold), free, sqrt(cost / samples), converged)
end
