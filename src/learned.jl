# A learned friction term: a small neural network inside the equation of motion.
# The physical terms stay; the network only has to explain what they cannot.

"""
A small network from joint speed to extra friction, with one hidden layer pair.
Its output is made odd in speed, so it is zero at rest and equal and opposite
for the two directions of motion.

- `weights`: all weights and biases in one vector
- `hidden`: width of the two hidden layers
- `speed_scale`: speed that maps to an input of 1, rad/s

# Examples

```julia
using ActuatorID, Random
p = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 1.0, limit = 60.0, delay = 0.01)
log = synthetic_log(p; rng = Xoshiro(1))
result = fit(log.t, log.command, log.angle)
learned = fit_friction(log.t, log.command, log.angle; physical = result)
learned.net(1.0)   # extra friction at 1 rad/s, rad/s^2: close to 0 here
```
"""
struct FrictionNet{T<:Real}
    weights::Vector{T}
    hidden::Int
    speed_scale::Float64
end

weight_count(hidden) = 2hidden + hidden^2 + hidden + hidden

# One pass through the network, without the odd symmetry. Written as plain loops:
# this runs at every solver step, and loops do not allocate.
function raw_output(weights, hidden, input)
    h = hidden
    output = zero(promote_type(eltype(weights), typeof(input)))
    for j in 1:h
        inner = weights[3h+h^2-h+j] * one(output)   # bias of the second layer
        for i in 1:h
            inner += weights[2h+(i-1)*h+j] * tanh(weights[i] * input + weights[h+i])
        end
        output += weights[3h+h^2+j] * tanh(inner)
    end
    return output
end

function (net::FrictionNet)(speed)
    input = speed / net.speed_scale
    return raw_output(net.weights, net.hidden, input) - raw_output(net.weights, net.hidden, -input)
end

# Small random inner weights and a zero output layer, so the network starts as
# "no extra friction" and the fit starts from the physical model.
function initial_weights(hidden, rng)
    weights = 0.5 .* randn(rng, weight_count(hidden))
    weights[3hidden+hidden^2+1:end] .= 0
    return weights
end

"""
Result of [`fit_friction`](@ref).

- `params`: the physical parameters, refined together with the network
- `net`: the learned extra friction, callable as `net(speed)`
- `rmse`: error left with the network, rad
- `physical_rmse`: error left by the physical model alone, rad
- `converged`: whether the optimizer reported convergence

# Examples

```julia
using ActuatorID, Random
p = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 1.0, limit = 60.0, delay = 0.01)
log = synthetic_log(p; rng = Xoshiro(1))
result = fit(log.t, log.command, log.angle)
learned = fit_friction(log.t, log.command, log.angle; physical = result)
learned.rmse, learned.physical_rmse   # (0.002, 0.002): this joint needs no learned term
```
"""
struct LearnedFit
    params::ServoParams{Float64}
    net::FrictionNet{Float64}
    free::Vector{Symbol}
    rmse::Float64
    physical_rmse::Float64
    converged::Bool
end

"""
    friction(fit::LearnedFit, speed)

Total friction of the fitted joint at `speed` (rad/s): viscous, Coulomb and learned,
in rad/s^2. Only meaningful for speeds the log actually reached.

# Examples

```julia
using ActuatorID, Random
p = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 1.0, limit = 60.0, delay = 0.01)
log = synthetic_log(p; rng = Xoshiro(1))
result = fit(log.t, log.command, log.angle)
learned = fit_friction(log.t, log.command, log.angle; physical = result)
friction(learned, 1.0)   # 3.06 rad/s^2; the true b + c is 3.0
```
"""
function friction(fit::LearnedFit, speed)
    p = fit.params
    return p.b * speed + p.c * tanh(speed / COULOMB_SMOOTHING) + fit.net(speed)
end

"""
    simulate(fit::LearnedFit, t, command; angle0 = command[1])

Joint angle predicted by the physical model with the learned friction.

# Examples

```julia
using ActuatorID, Random
p = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 1.0, limit = 60.0, delay = 0.01)
log = synthetic_log(p; rng = Xoshiro(1))
result = fit(log.t, log.command, log.angle)
learned = fit_friction(log.t, log.command, log.angle; physical = result)
angle = simulate(learned, log.t, log.command)   # 801-element Vector{Float64}, rad
```
"""
function simulate(fit::LearnedFit, t, command; angle0 = command[1], tol = 1e-8)
    return simulate(fit.params, t, command; angle0, tol, extra_friction = fit.net)
end

"""
    fit_friction(t, command, angle; physical = fit(t, command, angle), hidden = 6,
                 penalty = 1e-4, iterations = 300, rng = Random.Xoshiro(0), starts = 3)

Refine a physical fit with a learned friction term. Starting from `physical`, the
physical parameters and a small neural network of joint speed are fitted together.
The network adds friction the viscous and Coulomb terms cannot describe, such as
extra resistance when the joint starts to move.

`penalty` keeps the network small: it only grows where that lowers the error by more
than it costs, so a joint the physical model already describes gets a network close
to zero. The network is fitted from `starts` random starts and the best is kept.
Trust the learned curve only over the speeds present in the log.

# Examples

```julia
using ActuatorID, Random
p = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 1.0, limit = 60.0, delay = 0.01)
log = synthetic_log(p; rng = Xoshiro(1))
result = fit(log.t, log.command, log.angle)
learned = fit_friction(log.t, log.command, log.angle; physical = result)
learned.physical_rmse   # error of the physical model alone, rad
learned.rmse            # error with the learned term, rad
```
"""
function fit_friction(t, command, angle; physical::FitResult = fit(t, command, angle), hidden = 6,
        penalty = 1e-4, iterations = 300, max_delay = 0.2, rng = Random.Xoshiro(0), starts = 3)
    free = physical.free
    count = length(free)
    rates = diff(angle) ./ diff(t)
    speed_scale = max(sort(abs.(rates))[round(Int, 0.99 * length(rates))], 1e-3)

    weights = weight_count(hidden)
    function residual(x)
        p = with_free(physical.params, free, view(x, 1:count), max_delay)
        net = FrictionNet(x[count+1:end], hidden, speed_scale)
        model = simulate(p, t, command; angle0 = angle[1], tol = 1e-8, extra_friction = net, T = eltype(x))
        model === nothing && return fill(oftype(p.k, 1e3), length(angle) + weights)
        # error relative to what the physical fit left over, so the cost starts at 1,
        # followed by the penalty that keeps the network small
        scale = physical.rmse * sqrt(length(angle))
        return vcat((model .- angle) ./ scale, sqrt(penalty / weights) .* net.weights)
    end

    # a few network starts, the best kept: one start can stall in a local minimum, and which
    # one does changes with the last bits of floating point on a given machine
    physical_x = [encode(name, getfield(physical.params, name), max_delay) for name in free]
    results = [levenberg_marquardt(residual, vcat(physical_x, initial_weights(hidden, rng)); iterations) for _ in 1:starts]
    x, _, converged = results[argmin([cost for (_, cost, _) in results])]
    p = with_free(physical.params, free, x[1:count], max_delay)
    net = FrictionNet(x[count+1:end], hidden, speed_scale)
    model = simulate(p, t, command; angle0 = angle[1], extra_friction = net)
    rmse = sqrt(sum(abs2, model .- angle) / length(angle))
    return LearnedFit(p, net, free, rmse, physical.rmse, converged)
end
