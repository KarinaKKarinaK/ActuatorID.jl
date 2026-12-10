"""
    ServoParams(; k, b, c = 0.0, delay = 0.0)

Parameters of one position-controlled joint. Position data alone cannot
separate the inertia from the other terms, so each one is divided by it.

- `k`: position gain over inertia, 1/s^2
- `b`: viscous friction over inertia, 1/s
- `c`: Coulomb friction over inertia, rad/s^2
- `delay`: time between a command and the motor acting on it, s
"""
struct ServoParams{T<:Real}
    k::T
    b::T
    c::T
    delay::T
end

ServoParams(k, b, c, delay) = ServoParams(promote(k, b, c, delay)...)
ServoParams(; k, b, c = 0.0, delay = 0.0) = ServoParams(k, b, c, delay)

# Coulomb friction is smoothed below this speed so the model stays differentiable, rad/s
const COULOMB_SMOOTHING = 0.05

# Command at time `τ`: linear between samples, held constant outside the log.
function command_at(t, u, τ)
    τ <= t[1] && return u[1] * one(τ)
    τ >= t[end] && return u[end] * one(τ)
    i = clamp(searchsortedlast(t, ForwardDiff.value(τ)), 1, length(t) - 1)
    w = (τ - t[i]) / (t[i+1] - t[i])
    return (1 - w) * u[i] + w * u[i+1]
end

# State is [angle, speed]. The motor pulls the joint toward the delayed command.
function servo!(dx, x, p, τ)
    k, b, c, delay, t, u = p
    angle, speed = x
    dx[1] = speed
    dx[2] = k * (command_at(t, u, τ - delay) - angle) - b * speed -
            c * tanh(speed / COULOMB_SMOOTHING)
    return nothing
end

"""
    simulate(p, t, u; angle0 = u[1], speed0 = 0.0)

Joint angle at the times `t` when the commanded angle is `u` (same length as `t`).
Angles are in radians and times in seconds. Returns `nothing` if the solver fails.
"""
function simulate(p::ServoParams, t, u; angle0 = u[1], speed0 = 0.0, tol = 1e-8)
    length(t) == length(u) || throw(ArgumentError("t and u must have the same length"))
    T = promote_type(typeof(p.k), eltype(u), typeof(angle0), typeof(speed0), Float64)
    x0 = T[angle0, speed0]
    problem = ODEProblem(servo!, x0, (t[1], t[end]), (p.k, p.b, p.c, p.delay, t, u))
    # the optimizer sometimes tries parameters the solver gives up on; that is handled below
    solution = with_logger(NullLogger()) do
        solve(problem, Tsit5(); saveat = t, abstol = tol, reltol = tol)
    end
    length(solution.u) == length(t) || return nothing
    return [x[1] for x in solution.u]
end
