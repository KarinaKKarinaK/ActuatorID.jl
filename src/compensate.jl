"""
    compensate(arm, servos, t, path; acceleration = nothing, hold = false, solver = :semi_implicit, step = 0.001,
               knot = 0.04, horizon = 0.8, smoothness = 1e-6, lower = nothing, upper = nothing, margin = 0.2,
               iterations = 30, tolerance = 1e-4, angles0 = path[1, :])

Feedforward compensation: the commands that make the simulated arm (`servos` as fitted, with the
firmware ramp `acceleration` if it has one) follow `path` (one row per sample of `t`, one column per
joint, rad) as closely as it can. Sending the path itself leaves the arm behind by the delay, the
ramp and the motor's lag, short at friction and flat at the torque limit; the commands found here
lead and overshoot the path to make up for that, in the model.

The commands are the path plus an offset per joint, piecewise linear between knots every `knot`
seconds, starting from the path sent early by each joint's lag in the model. The offsets minimise the mean squared tracking error plus `smoothness` (s²) times the
mean squared rate of change of the offsets, by Levenberg-Marquardt. Its Jacobian comes from
ForwardDiff through [`simulate_arm`](@ref), in one pass: knots more than `horizon` seconds apart,
and the same knot on every joint, share one derivative direction, so the coupling between joints
and effects that last longer than `horizon` are left out of the Jacobian. The cost itself is always
the full simulation, and a step is kept only if it lowers it.

Commands stay within `lower` and `upper` (rad, one per joint or one number); by default within
`margin` of the path's own range on each joint. Pass the joint ranges of the arm where it has them.

Returns a named tuple: `commands` (same shape as `path`), `angles` (the simulated arm with them),
`rmse` (tracking error per joint, rad), `raw_angles` and `raw_rmse` (the same with the path itself
sent as the commands), `iterations` and `converged`.

The result is only as good as the model: on a real arm the gain is smaller than in the model
(benchmark/results/compensate.md).

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
names, servos = load_servos(joinpath(folder, "start.toml"))
t = collect(0:0.01:3.0)
path = repeat([0.0 -0.5 0.3 0.0 0.0 0.5], length(t))
path[:, 2] .+= 0.3 .* sin.(2pi .* t)
result = compensate(arm, servos, t, path; acceleration = 40.0)
result.raw_rmse     # tracking error per joint sending the path itself, rad
result.rmse         # with result.commands, smaller
```
"""
function compensate(arm::Arm, servos, t, path; acceleration = nothing, hold = false, solver = :semi_implicit, step = 0.001,
        knot = 0.04, horizon = 0.8, smoothness = 1e-6, lower = nothing, upper = nothing, margin = 0.2,
        iterations = 30, tolerance = 1e-4, angles0 = path[1, :])
    t, path = collect(Float64, t), Matrix{Float64}(path)
    N, n = size(path)
    length(t) == N || throw(ArgumentError("path must have one row per sample of t"))
    n == length(arm) == length(servos) || throw(ArgumentError("need one path column and one JointServo per joint"))
    knot > 0 && horizon > 0 && smoothness >= 0 || throw(ArgumentError("knot and horizon must be positive, smoothness not negative"))
    bound(value, fallback) = value === nothing ? fallback : value isa Number ? fill(Float64(value), n) : collect(Float64, value)
    lo = bound(lower, vec(minimum(path; dims = 1)) .- margin)
    hi = bound(upper, vec(maximum(path; dims = 1)) .+ margin)
    all(lo .<= hi) || throw(ArgumentError("lower must not be above upper"))

    # sample s lies between knots left[s] and left[s] + 1, with weight w[s] on the right one
    K = max(2, ceil(Int, (t[end] - t[1]) / knot - 1e-9) + 1)
    where_ = (t .- t[1]) ./ knot
    left = clamp.(floor.(Int, where_) .+ 1, 1, K - 1)
    w = where_ .- (left .- 1)
    at_knots = [value_at(t, view(path, :, j), t[1] + (k - 1) * knot) for k in 1:K, j in 1:n]
    colors = clamp(ceil(Int, horizon / knot) + 1, 2, K)

    function commands_of(X)
        C = similar(X, N, n)
        for j in 1:n, s in 1:N
            C[s, j] = clamp(path[s, j] + (1 - w[s]) * X[left[s], j] + w[s] * X[left[s]+1, j], lo[j], hi[j])
        end
        return C
    end
    simulated(C) = simulate_arm(arm, servos, t, C; angles0, hold, solver, step, acceleration)
    rate = smoothness / ((K - 1) * knot^2)
    cost(X, r) = sum(abs2, r) / N + rate * sum(abs2, diff(X; dims = 1))
    project(X) = clamp.(X, lo' .- at_knots, hi' .- at_knots)

    X = zeros(K, n)
    raw = simulated(commands_of(X))
    raw === nothing && throw(ArgumentError("the simulation fails with the path itself as commands"))
    r = raw .- path
    # start from the path sent early by each joint's lag: the shift that best lines its response up with the path
    lag = map(1:n) do j
        shifts = 0:min(0.3, (t[end] - t[1]) / 2) / knot
        shifts[argmin([sum(abs2, value_at.(Ref(t), Ref(view(raw, :, j)), t .+ d * knot) .- view(path, :, j)) for d in shifts])] * knot
    end
    early = project([value_at(t, view(path, :, j), t[1] + (k - 1 + lag[j] / knot) * knot) - at_knots[k, j] for k in 1:K, j in 1:n])
    angles = simulated(commands_of(early))
    angles !== nothing && cost(early, angles .- path) < cost(X, r) && ((X, r) = (early, angles .- path))
    smooth = zeros(K - 1, K)
    for k in 1:K-1
        smooth[k, k], smooth[k, k+1] = -1.0, 1.0
    end
    S = rate * (smooth' * smooth)
    μ, done, converged = 1e-3, 0, false
    for _ in 1:iterations
        seeds(e) = vec(simulated(commands_of(X .+ e[mod1.(1:K, colors)])))
        D = ForwardDiff.jacobian(seeds, zeros(colors), ForwardDiff.JacobianConfig(seeds, zeros(colors), ForwardDiff.Chunk(colors)))
        H, g = Vector{Matrix{Float64}}(undef, n), Vector{Vector{Float64}}(undef, n)
        for j in 1:n
            J = zeros(N, K)
            for s in 1:N, c in 1:colors
                # the knot of this colour whose reach (from the knot before it, `colors` knots on) holds sample s
                k = left[s] + 1 - mod(left[s] + 1 - c, colors)
                k >= 1 && (J[s, k] = D[(j-1)*N+s, c])
            end
            H[j] = J' * J ./ N .+ S
            g[j] = J' * view(r, :, j) ./ N .+ S * view(X, :, j)
        end
        kept = false
        for _ in 1:10
            Xn = project(reduce(hcat, [-(Symmetric(H[j] + μ * Diagonal(diag(H[j]) .+ 1e-12))) \ g[j] for j in 1:n]) .+ X)
            angles = simulated(commands_of(Xn))
            c = angles === nothing ? Inf : cost(Xn, angles .- path)
            if c < cost(X, r)
                gain = (cost(X, r) - c) / cost(X, r)
                X, r, μ, kept = Xn, angles .- path, max(μ / 3, 1e-9), true
                converged = gain < tolerance
                break
            end
            μ *= 4
        end
        done += 1
        (!kept || converged) && (converged = true; break)
    end
    commands = commands_of(X)
    per_joint(e) = vec(sqrt.(sum(abs2, e; dims = 1) ./ N))
    return (; commands, angles = r .+ path, rmse = per_joint(r), raw_angles = raw, raw_rmse = per_joint(raw .- path),
            iterations = done, converged)
end

# value of the samples `y` at the times `t` at time `x`, by linear interpolation, held past the ends
function value_at(t, y, x)
    x <= t[1] && return y[1]
    x >= t[end] && return y[end]
    i = searchsortedlast(t, x)
    return y[i] + (y[i+1] - y[i]) * (x - t[i]) / (t[i+1] - t[i])
end
