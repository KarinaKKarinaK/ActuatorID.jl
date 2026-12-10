"""
    ServoParams(; k, kv = 0, b = 0, c = 0, limit = Inf, delay = 0,
                gravity_sin = 0, gravity_cos = 0)

Parameters of one position-controlled joint, such as a bus servo in a robot arm.
Position data alone cannot separate the inertia from the other terms, so every
torque is divided by the inertia the joint has to move.

- `k`: position gain of the motor controller, 1/s^2
- `kv`: velocity gain of the motor controller, 1/s
- `b`: viscous friction of the joint, 1/s
- `c`: Coulomb friction of the joint, rad/s^2
- `limit`: largest acceleration the motor can produce (its torque limit), rad/s^2
- `delay`: time between a command and the motor acting on it, s
- `gravity_sin`, `gravity_cos`: gravity load as `gravity_sin * sin(angle) + gravity_cos * cos(angle)`, rad/s^2

The acceleration of the joint is

    clamp(k * (command - angle) - kv * speed, -limit, limit)
        - b * speed - c * sign(speed) + gravity
"""
struct ServoParams{T<:Real}
    k::T
    kv::T
    b::T
    c::T
    limit::T
    delay::T
    gravity_sin::T
    gravity_cos::T
end

ServoParams(values::Vararg{Real,8}) = ServoParams(promote(values...)...)

function ServoParams(; k, kv = 0.0, b = 0.0, c = 0.0, limit = Inf, delay = 0.0,
        gravity_sin = 0.0, gravity_cos = 0.0)
    return ServoParams(k, kv, b, c, limit, delay, gravity_sin, gravity_cos)
end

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

# State is [angle, speed]. The motor pulls the joint toward the delayed command
# with a torque that cannot exceed its limit; friction and gravity act on top.
function servo!(dx, x, (p, t, u), τ)
    angle, speed = x
    motor = clamp(p.k * (command_at(t, u, τ - p.delay) - angle) - p.kv * speed, -p.limit, p.limit)
    dx[1] = speed
    dx[2] = motor - p.b * speed - p.c * tanh(speed / COULOMB_SMOOTHING) +
            p.gravity_sin * sin(angle) + p.gravity_cos * cos(angle)
    return nothing
end

"""
    simulate(p, t, command; angle0 = command[1], speed0 = 0.0)

Joint angle at the times `t` when the commanded angle is `command` (same length as `t`).
Angles are in radians and times in seconds. Returns `nothing` if the solver fails.
"""
function simulate(p::ServoParams, t, command; angle0 = command[1], speed0 = 0.0, tol = 1e-8)
    length(t) == length(command) ||
        throw(ArgumentError("t and command must have the same length"))
    T = promote_type(typeof(p.k), eltype(command), typeof(angle0), typeof(speed0), Float64)
    problem = ODEProblem(servo!, T[angle0, speed0], (t[1], t[end]), (p, t, command))
    # the optimizer sometimes tries parameters the solver gives up on; that is handled below
    solution = with_logger(NullLogger()) do
        solve(problem, Tsit5(); saveat = t, abstol = tol, reltol = tol)
    end
    length(solution.u) == length(t) || return nothing
    return [x[1] for x in solution.u]
end
