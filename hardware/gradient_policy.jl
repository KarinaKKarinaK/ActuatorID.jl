# Train the feedback policy of hardware/learned_policy.py by exact gradients through the
# fitted arm model, instead of random search in MuJoCo.
#
#   julia --project -t 2 hardware/gradient_policy.jl [values]     # default so101_calibrated_mixed
#   python hardware/learned_policy.py sim so101_new_calib.xml       # scores it in MuJoCo with the others
#
# The policy is the same as in learned_policy.py: per joint, the command is the target plus
# weights . inputs (error, speed, last addition, angle, target speed, 1, each scaled), held
# within REACH, 50 times a second. The arm is simulated here in closed loop with the physics
# of `simulate_arm` (semi-implicit steps of 1 ms, each motor seeing its command `delay`
# late), and Levenberg-Marquardt fits the 36 weights to the tracking error, with the
# Jacobian from ForwardDiff. Writes hardware/policy/learned_gradient_<values>.csv.

using ActuatorID
using LinearAlgebra: Diagonal
using Printf
using Random

const RATE, STEP, AMPLITUDE, REACH = 50, 0.001, 0.2, 0.3
const SCALE = [0.2, 2.0, 0.2, 0.2, 1.0, 1.0]
names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
offset = ([2047, 1400, 2500, 2047, 2047, 2047] .- [2048, 2048, 2048, 2048, 2048, 1426]) .* (2pi / 4096)
arm, _ = load_arm(joinpath(@__DIR__, "..", "validation", "data", "arm", "arm.toml"))
values = get(ARGS, 1, "so101_calibrated_mixed")
_, servos = load_servos(joinpath(@__DIR__, "results", "$values.toml"))

# the targets of learned_policy.py: three waves of 0.2 to 1.2 Hz per joint, eased in over 1 s
function targets(seed, duration)
    rng = Xoshiro(seed)
    t = collect(0:1/RATE:duration-1e-9)
    path = zeros(length(t), 6)
    for j in 1:6
        f, phase = 0.2 .+ rand(rng, 3), 2pi .* rand(rng, 3)
        wave = [sum(sin.(2pi .* f .* τ .+ phase) .- sin.(phase)) for τ in t]
        path[:, j] = AMPLITUDE .* wave ./ maximum(abs, wave) .* clamp.(t ./ 1.0, 0, 1)
    end
    rate = similar(path)  # as numpy.gradient: central differences, one-sided at the ends
    rate[2:end-1, :] = (path[3:end, :] .- path[1:end-2, :]) .* (RATE / 2)
    rate[1, :] = (path[2, :] .- path[1, :]) .* RATE
    rate[end, :] = (path[end, :] .- path[end-1, :]) .* RATE
    return path, rate
end

# closed loop: returns the residuals (tracking error, and the change of the addition weighted
# as learned_policy.py's reward weighs it) for one target sequence
function rollout(weights::AbstractMatrix{T}, path, rate) where {T}
    ticks = size(path, 1)
    q, v = T.(offset), zeros(T, 6)
    commands = zeros(T, ticks, 6)
    last_q, last_action = copy(q), zeros(T, 6)
    residuals = T[]
    per_tick = round(Int, 1 / (RATE * STEP))
    for k in 1:ticks
        angles = q .- offset
        speed = k == 1 ? zeros(T, 6) : (q .- last_q) .* RATE
        inputs = hcat(path[k, :] .- angles, speed, last_action, angles, rate[k, :], ones(6)) ./ SCALE'
        action = clamp.(vec(sum(weights .* inputs; dims = 2)), -REACH, REACH)
        append!(residuals, path[k, :] .- angles)
        k > 1 && append!(residuals, sqrt(0.05) .* (action .- last_action))
        commands[k, :] = clamp.(path[k, :] .+ action, -REACH, REACH) .+ offset
        last_q, last_action = copy(q), action
        for sub in 0:per_tick-1
            time = (k - 1 + sub / per_tick) / RATE
            drive, resist = zeros(T, 6), zeros(T, 6)
            for i in 1:6
                s = servos[i]
                # the command sent `delay` ago, held between ticks; before the start, the first
                tick = clamp(floor(Int, (time - s.delay) * RATE + 1e-9) + 1, 1, k)
                wanted = s.kp * (commands[tick, i] - q[i]) - s.kv * v[i]
                drive[i] = clamp(wanted, -s.limit, s.limit) - s.damping * v[i] -
                           s.friction * tanh(v[i] / ActuatorID.COULOMB_SMOOTHING)
                slope = s.friction * (1 - tanh(v[i] / ActuatorID.COULOMB_SMOOTHING)^2) / ActuatorID.COULOMB_SMOOTHING
                resist[i] = s.armature + STEP * (s.damping + slope + (abs(wanted) < s.limit ? s.kv : zero(s.kv)))
            end
            inertia = mass_matrix(arm, q) + Diagonal(resist)
            v = v .+ STEP .* (inertia \ (drive .- bias_forces(arm, q, v)))
            q = q .+ STEP .* v
        end
    end
    return residuals
end

episodes = [targets(seed, 4.0) for seed in 1:6]
residual(x) = reduce(vcat, [rollout(reshape(x, 6, 6), p, r) for (p, r) in episodes])
cost(x) = sum(abs2, residual(x)) / length(residual(x))
x0 = zeros(36)
@printf("no policy: %.1f mrad RMS on the training sequences\n", 1000 * sqrt(cost(x0)))
seconds = @elapsed x, _, converged = ActuatorID.levenberg_marquardt(residual, x0; iterations = 30, max_step = 0.5)
@printf("trained in %.0f s (%s): %.1f mrad RMS on the training sequences\n", seconds, converged ? "converged" : "30 iterations",
    1000 * sqrt(cost(x)))
out = joinpath(@__DIR__, "policy", "learned_gradient_$values.csv")
open(out, "w") do io
    for row in eachrow(reshape(x, 6, 6))
        println(io, join((@sprintf("%.10g", w) for w in row), ","))
    end
end
println("wrote $out")
