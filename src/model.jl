"""
    ServoParams(; k, kv = 0, b = 0, c = 0, limit = Inf, delay = 0,
                gravity_sin = 0, gravity_cos = 0, deadband = 0, backlash = 0)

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
- `deadband`: the controller ignores position errors smaller than this, rad
- `backlash`: total play in the gears between motor and output shaft, rad

The acceleration of the motor side is

    clamp(k * dead(command - measured) - kv * speed, -limit, limit)
        - b * speed - c * sign(speed) + gravity

where `dead` removes the deadband. With backlash, `measured` is the output shaft,
which only follows the motor once the play has been taken up.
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
    deadband::T
    backlash::T
end

ServoParams(values::Vararg{Real,10}) = ServoParams(promote(values...)...)

function ServoParams(; k, kv = 0.0, b = 0.0, c = 0.0, limit = Inf, delay = 0.0,
        gravity_sin = 0.0, gravity_cos = 0.0, deadband = 0.0, backlash = 0.0)
    return ServoParams(k, kv, b, c, limit, delay, gravity_sin, gravity_cos, deadband, backlash)
end

# No friction beyond the viscous and Coulomb terms of `ServoParams`.
no_extra_friction(speed) = zero(speed)

# Coulomb friction is smoothed below this speed so the model stays differentiable, rad/s
const COULOMB_SMOOTHING = 0.05

# Index of the last sample at or before `time`. Logs are usually evenly spaced, so the
# index is first guessed by arithmetic and only searched for when the guess is wrong.
function sample_before(t, time)
    n = length(t)
    guess = clamp(1 + floor(Int, (time - t[1]) / (t[n] - t[1]) * (n - 1)), 1, n - 1)
    @inbounds t[guess] <= time < t[guess+1] && return guess
    return clamp(searchsortedlast(t, time), 1, n - 1)
end

# Command at time `τ`: linear between samples, held constant outside the log.
function command_at(t, u, τ)
    τ <= t[1] && return u[1] * one(τ)
    τ >= t[end] && return u[end] * one(τ)
    i = sample_before(t, ForwardDiff.value(τ))
    w = (τ - t[i]) / (t[i+1] - t[i])
    return (1 - w) * u[i] + w * u[i+1]
end

# Position error with the deadband removed: zero inside it, shifted outside.
dead(error, deadband) = error - clamp(error, -deadband, deadband)

# Share of the motor speed that reaches the output shaft, between 0 and 1. The shaft
# is carried along only while the motor pushes against the end of the play.
function engaged(slack, speed, backlash)
    half = backlash / 2
    width = half / 10 + 1e-5
    forward = (1 + tanh((slack - half) / width)) / 2 * (1 + tanh(speed / COULOMB_SMOOTHING)) / 2
    backward = (1 + tanh((-slack - half) / width)) / 2 * (1 - tanh(speed / COULOMB_SMOOTHING)) / 2
    return forward + backward
end

# State is [angle, speed] of the motor side, plus the output shaft angle when there
# is backlash. The motor pulls toward the delayed command with a torque that cannot
# exceed its limit; friction and gravity act on top. `extra` is any further friction
# as a function of speed, subtracted like the others. The state is a small fixed-size
# vector, so a solver step allocates nothing.
function servo(x, (p, t, u, extra), τ)
    angle, speed = x[1], x[2]
    measured = length(x) == 3 ? x[3] : angle
    error = dead(command_at(t, u, τ - p.delay) - measured, p.deadband)
    motor = clamp(p.k * error - p.kv * speed, -p.limit, p.limit)
    push = motor - p.b * speed - p.c * tanh(speed / COULOMB_SMOOTHING) - extra(speed) +
           p.gravity_sin * sin(angle) + p.gravity_cos * cos(angle)
    length(x) == 3 || return SVector(speed, push)
    return SVector(speed, push, speed * engaged(angle - x[3], speed, p.backlash))
end

# Solve and return the states at the times `t`, or `nothing` if the solver gave up or
# the state ran off to infinity, which wild trial parameters can cause.
function quiet_solve(problem, t, tol)
    solution = try
        with_logger(NullLogger()) do
            solve(problem, Tsit5(); saveat = t, abstol = tol, reltol = tol)
        end
    catch error
        error isa DomainError || rethrow()
        return nothing
    end
    return length(solution.u) == length(t) ? solution : nothing
end

"""
    simulate(p, t, command; angle0 = command[1], speed0 = 0.0, extra_friction = speed -> 0)

Joint angle at the times `t` when the commanded angle is `command` (same length as `t`).
Angles are in radians and times in seconds. `extra_friction` is any friction beyond
the viscous and Coulomb terms, as a function of speed in rad/s that returns rad/s^2.
Returns `nothing` if the solver fails.
"""
function simulate(p::ServoParams, t, command; angle0 = command[1], speed0 = 0.0, tol = 1e-8,
        extra_friction = no_extra_friction, T = Float64)
    length(t) == length(command) ||
        throw(ArgumentError("t and command must have the same length"))
    T = promote_type(typeof(p.k), eltype(command), typeof(angle0), typeof(speed0), T)
    # with backlash the output shaft is a third state, and it is what the encoder reads
    x0 = p.backlash > 0 ? SVector{3,T}(angle0, speed0, angle0) : SVector{2,T}(angle0, speed0)
    problem = ODEProblem(servo, x0, (t[1], t[end]), (p, t, command, extra_friction))
    solution = quiet_solve(problem, t, tol)
    solution === nothing && return nothing
    return [x[end == 3 ? 3 : 1] for x in solution.u]
end
