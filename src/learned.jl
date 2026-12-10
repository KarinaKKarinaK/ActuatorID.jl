# A learned friction term: a small neural network inside the equation of motion.
# The physical terms stay; the network only has to explain what they cannot.

"""
A small network from joint speed to extra friction, with one hidden layer pair.
Its output is made odd in speed, so it is zero at rest and equal and opposite
for the two directions of motion.

- `weights`: all weights and biases in one vector
- `hidden`: width of the two hidden layers
- `speed_scale`: speed that maps to an input of 1, rad/s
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
"""
function friction(fit::LearnedFit, speed)
    p = fit.params
    return p.b * speed + p.c * tanh(speed / COULOMB_SMOOTHING) + fit.net(speed)
end

"""
    simulate(fit::LearnedFit, t, command; angle0 = command[1])

Joint angle predicted by the physical model with the learned friction.
"""
function simulate(fit::LearnedFit, t, command; angle0 = command[1], tol = 1e-8)
    return simulate(fit.params, t, command; angle0, tol, extra_friction = fit.net)
end

"""
    fit_friction(t, command, angle; physical = fit(t, command, angle), hidden = 6,
                 penalty = 1e-4, iterations = 400, rng = Random.Xoshiro(0))

Refine a physical fit with a learned friction term. Starting from `physical`, the
physical parameters and a small neural network of joint speed are fitted together.
The network adds friction the viscous and Coulomb terms cannot describe, such as
extra resistance when the joint starts to move.

`penalty` keeps the network small: it only grows where that lowers the error by more
than it costs, so a joint the physical model already describes gets a network close
to zero. Trust the learned curve only over the speeds present in the log.
"""
function fit_friction(t, command, angle; physical::FitResult = fit(t, command, angle), hidden = 6,
        penalty = 1e-4, iterations = 400, max_delay = 0.2, rng = Random.Xoshiro(0))
    free = physical.free
    count = length(free)
    rates = diff(angle) ./ diff(t)
    speed_scale = max(sort(abs.(rates))[round(Int, 0.99 * length(rates))], 1e-3)

    function loss(x)
        p = with_free(physical.params, free, view(x, 1:count), max_delay)
        net = FrictionNet(x[count+1:end], hidden, speed_scale)
        failed = oftype(p.k, 1e6)
        # a tight tolerance: the gain from the network is small next to the solver's own error
        model = simulate(p, t, command; angle0 = angle[1], tol = 1e-10, extra_friction = net, T = eltype(x))
        model === nothing && return failed
        # error relative to what the physical fit left over, so the loss starts at 1
        error = sum(abs2, model .- angle) / length(angle) / physical.rmse^2
        isfinite(error) || return failed
        return error + penalty * sum(abs2, net.weights) / length(net.weights)
    end

    x0 = vcat([encode(name, getfield(physical.params, name), max_delay) for name in free],
        initial_weights(hidden, rng))
    config = ForwardDiff.GradientConfig(loss, x0, ForwardDiff.Chunk(min(length(x0), 12)))
    gradient!(g, x) = ForwardDiff.gradient!(g, loss, x, config)
    result = optimize(loss, gradient!, x0, LBFGS(), Optim.Options(; iterations))

    x = Optim.minimizer(result)
    p = with_free(physical.params, free, x[1:count], max_delay)
    net = FrictionNet(x[count+1:end], hidden, speed_scale)
    model = simulate(p, t, command; angle0 = angle[1], extra_friction = net)
    rmse = sqrt(sum(abs2, model .- angle) / length(angle))
    return LearnedFit(p, net, free, rmse, physical.rmse, Optim.converged(result))
end
