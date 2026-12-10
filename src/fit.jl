"""
Result of [`fit`](@ref).

- `params`: the fitted parameters
- `stderr`: one standard error for each parameter, from the noise left in the fit
- `rmse`: root mean square difference between model and measurement, rad
- `converged`: whether the optimizer reported convergence
"""
struct FitResult
    params::ServoParams{Float64}
    stderr::ServoParams{Float64}
    rmse::Float64
    converged::Bool
end

# The optimizer works on unbounded numbers. Logs keep k, b and c positive,
# and a logistic keeps the delay between 0 and max_delay.
function to_params(x, max_delay)
    return ServoParams(exp(x[1]), exp(x[2]), exp(x[3]), max_delay / (1 + exp(-x[4])))
end

function from_params(p::ServoParams, max_delay)
    share = clamp(p.delay / max_delay, 1e-4, 1 - 1e-4)
    return [log(p.k), log(p.b), log(max(p.c, 1e-6)), log(share / (1 - share))]
end

# A failed simulation gets a large finite error so the line search can back off.
function mean_square_error(p, t, command, angle; tol = 1e-7)
    failed = oftype(p.k, 1e6)
    all(isfinite, (p.k, p.b, p.c, p.delay)) || return failed
    model = simulate(p, t, command; angle0 = angle[1], tol)
    model === nothing && return failed
    error = sum(abs2, model .- angle) / length(angle)
    return isfinite(error) ? error : failed
end

# Slow, medium and fast joints, each close to critically damped.
function default_starts()
    return [ServoParams(; k, b = 1.4 * sqrt(k), c = 0.5, delay = 0.01) for k in (30.0, 150.0, 600.0)]
end

# Standard errors from the sensitivity of the model to each parameter.
function standard_errors(p, t, command, angle)
    q = [p.k, p.b, p.c, p.delay]
    model(q) = simulate(ServoParams(q...), t, command; angle0 = angle[1], tol = 1e-7)
    jacobian = ForwardDiff.jacobian(model, q)
    residual = model(q) .- angle
    variance = sum(abs2, residual) / max(1, length(angle) - length(q))
    errors = sqrt.(abs.(diag(variance .* pinv(jacobian' * jacobian))))
    return ServoParams(errors...)
end

"""
    fit(t, command, angle; max_delay = 0.2, starts = default_starts(), iterations = 300)

Fit a [`ServoParams`](@ref) model to a log of one joint: times `t` in seconds,
commanded angle and measured angle in radians. The joint should be at rest when
the log starts. The search runs from each of `starts` and keeps the best result.
"""
function fit(t, command, angle; max_delay = 0.2, starts = default_starts(), iterations = 300)
    length(t) == length(command) == length(angle) ||
        throw(ArgumentError("t, command and angle must have the same length"))
    length(t) >= 10 || throw(ArgumentError("need at least 10 samples"))
    issorted(t; lt = <=) || throw(ArgumentError("t must be strictly increasing"))

    loss(x) = mean_square_error(to_params(x, max_delay), t, command, angle)
    gradient!(g, x) = ForwardDiff.gradient!(g, loss, x)
    options = Optim.Options(; iterations)
    results = [optimize(loss, gradient!, from_params(s, max_delay), LBFGS(), options) for s in starts]
    best = argmin(Optim.minimum, results)

    p = to_params(Optim.minimizer(best), max_delay)
    return FitResult(p, standard_errors(p, t, command, angle), sqrt(Optim.minimum(best)), Optim.converged(best))
end
