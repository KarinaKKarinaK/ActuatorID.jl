"""
    ServoParams(; k, kv = 0, b = 0, c = 0, limit = Inf, delay = 0,
                gravity_sin = 0, gravity_cos = 0, deadband = 0, backlash = 0,
                load_friction = 0, profile_acceleration = Inf, profile_speed = Inf)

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
- `load_friction`: extra Coulomb friction per unit of motor torque, as in a loaded
  gearbox (Duclusaud et al. 2024), no unit
- `profile_acceleration`, `profile_speed`: limits of the motion profile some servos
  apply to a new target before the controller sees it, rad/s^2 and rad/s

The acceleration of the motor side is

    motor = clamp(k * dead(target - measured) - kv * speed, -limit, limit)
    motor - b * speed - (c + load_friction * |motor|) * sign(speed) + gravity

where `dead` removes the deadband, `target` is the delayed command after the motion
profile, and with backlash `measured` is the output shaft, which only follows the
motor once the play has been taken up.

# Examples

```jldoctest
julia> p = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 1.0, limit = 60.0, delay = 0.01);

julia> p.k, p.delay
(400.0, 0.01)
```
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
    load_friction::T
    profile_acceleration::T
    profile_speed::T
end

ServoParams(values::Vararg{Real,13}) = ServoParams(promote(values...)...)

function ServoParams(; k, kv = 0.0, b = 0.0, c = 0.0, limit = Inf, delay = 0.0,
        gravity_sin = 0.0, gravity_cos = 0.0, deadband = 0.0, backlash = 0.0,
        load_friction = 0.0, profile_acceleration = Inf, profile_speed = Inf)
    return ServoParams(k, kv, b, c, limit, delay, gravity_sin, gravity_cos, deadband, backlash,
        load_friction, profile_acceleration, profile_speed)
end

# No friction beyond the viscous and Coulomb terms of `ServoParams`.
no_extra_friction(speed) = zero(speed)

# Coulomb friction is smoothed below this speed so the model stays differentiable, rad/s
const COULOMB_SMOOTHING = 0.05

# With `hold`, a command stays at its value until the last fifth of the sample and
# then moves to the next one. A real servo holds a command until the next one
# arrives; the short ramp keeps the model differentiable in the delay.
const HOLD_RAMP = 0.2

# Index of the last sample at or before `time`. Logs are usually evenly spaced, so the
# index is first guessed by arithmetic and only searched for when the guess is wrong.
function sample_before(t, time)
    n = length(t)
    guess = clamp(1 + floor(Int, (time - t[1]) / (t[n] - t[1]) * (n - 1)), 1, n - 1)
    @inbounds t[guess] <= time < t[guess+1] && return guess
    return clamp(searchsortedlast(t, time), 1, n - 1)
end

# Command at time `τ`, constant outside the log. `ramp` is the share of a sample over
# which the command moves to the next value: 1 gives a straight line between samples.
function command_at(t, u, τ, ramp = 1.0)
    τ <= t[1] && return u[1] * one(τ)
    τ >= t[end] && return u[end] * one(τ)
    i = sample_before(t, ForwardDiff.value(τ))
    w = (τ - t[i]) / (t[i+1] - t[i])
    ramp == 1 && return (1 - w) * u[i] + w * u[i+1]
    # held command: the change from one value to the next is a short ramp centred on
    # the sample time, so on average it happens exactly when the new command was sent
    half = ramp / 2
    w < half && return u[i] - (u[i] - u[max(i - 1, 1)]) * (half - w) / ramp
    w > 1 - half && return u[i] + (u[i+1] - u[i]) * (w - (1 - half)) / ramp
    return u[i] * one(w)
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

# How quickly the motion profile's speed follows its own plan, s.
const PROFILE_LAG = 0.004

# Rate of change of the profiled target `r` and its speed `v`: head for the commanded
# angle as fast as the speed limit allows while still able to stop there in time.
function profile_rates(p, command, r, v)
    gap = command - r
    distance = sqrt(gap^2 + 1e-12)
    planned = min(p.profile_speed, sqrt(2 * p.profile_acceleration * distance)) * gap / distance
    return v, clamp((planned - v) / PROFILE_LAG, -p.profile_acceleration, p.profile_acceleration)
end

# State is [angle, speed] of the motor side, then the output shaft angle if there is
# backlash, then the profiled target and its speed if there is a motion profile.
# The motor pulls toward the target with a torque that cannot exceed its limit;
# friction and gravity act on top. `extra` is any further friction as a function of
# speed. The state is a small fixed-size vector, so a solver step allocates nothing.
function servo(x, (p, t, u, extra, ramp), τ)
    angle, speed = x[1], x[2]
    # which extra states exist follows from the length of the state, which the compiler
    # knows, so each case compiles to straight-line code
    loose = length(x) == 3 || length(x) == 5
    profiled = length(x) >= 4
    measured = loose ? x[3] : angle
    command = command_at(t, u, τ - p.delay, ramp)
    target = profiled ? x[end-1] : command
    motor = clamp(p.k * dead(target - measured, p.deadband) - p.kv * speed, -p.limit, p.limit)
    coulomb = p.c + p.load_friction * abs(motor)
    push = motor - p.b * speed - coulomb * tanh(speed / COULOMB_SMOOTHING) - extra(speed) +
           p.gravity_sin * sin(angle) + p.gravity_cos * cos(angle)
    if loose
        shaft = speed * engaged(angle - x[3], speed, p.backlash)
        profiled || return SVector(speed, push, shaft)
        return SVector(speed, push, shaft, profile_rates(p, command, x[4], x[5])...)
    end
    profiled || return SVector(speed, push)
    return SVector(speed, push, profile_rates(p, command, x[3], x[4])...)
end

# Solve and return the states at the times `t`, or `nothing` if the solver gave up or
# the state ran off to infinity, which wild trial parameters can cause.
function quiet_solve(problem, t, tol)
    try
        return tsit5(problem, t, tol)
    catch error
        error isa DomainError || rethrow()
        return nothing
    end
end

"""
    simulate(p, t, command; angle0 = command[1], speed0 = 0.0, hold = false,
             extra_friction = speed -> 0)

Joint angle at the times `t` when the commanded angle is `command` (same length as `t`).
Angles are in radians and times in seconds. With `hold = true` each command is kept
until the next sample, as a servo keeps its last target; otherwise the command moves
in a straight line between samples. `extra_friction` is any friction beyond the
viscous and Coulomb terms, as a function of speed in rad/s that returns rad/s^2.
Returns `nothing` if the solver fails.

# Examples

```julia
using ActuatorID
p = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 1.0, limit = 60.0, delay = 0.01)
t, command = test_signal(; duration = 2.0)
angle = simulate(p, t, command)    # 201-element Vector{Float64}, rad
round(angle[end]; digits = 3)      # 0.15
```
"""
function simulate(p::ServoParams, t, command; angle0 = command[1], speed0 = 0.0, tol = 1e-8,
        extra_friction = no_extra_friction, T = Float64, hold = false)
    length(t) == length(command) ||
        throw(ArgumentError("t and command must have the same length"))
    T = promote_type(typeof(p.k), eltype(command), typeof(angle0), typeof(speed0), T)
    # with backlash the output shaft is a third state, and it is what the encoder reads
    # the output shaft, when there is backlash, is what the encoder reads; the motion
    # profile starts settled on the first command
    loose, profiled = p.backlash > 0, isfinite(p.profile_acceleration)
    start = T[angle0, speed0]
    loose && push!(start, angle0)
    profiled && append!(start, (command[1], 0.0))
    problem = ODEProblem(servo, SVector{length(start),T}(start), (t[1], t[end]), (p, t, command, extra_friction, hold ? HOLD_RAMP : 1.0))
    solution = quiet_solve(problem, t, tol)
    solution === nothing && return nothing
    read = loose ? 3 : 1
    return [x[read] for x in solution]
end
