# Train the feedback policy of hardware/learned_policy.py by exact gradients through the
# fitted arm model, instead of random search in MuJoCo.
#
#   julia --project -t 2 hardware/gradient_policy.jl [values]     # default so101_calibrated_mixed
#   julia --project -t 2 hardware/gradient_policy.jl NAME a.toml b.toml ...   # one policy for several arms
#   julia --project -t 2 hardware/gradient_policy.jl NAME values values@0.25  # empty and holding 250 g
#   python hardware/learned_policy.py sim so101_new_calib.xml       # scores it in MuJoCo with the others
#
# The policy is the same as in learned_policy.py: per joint, the command is the target plus
# weights . inputs (error, speed, last addition, angle, target speed, 1, each scaled), held
# within REACH, 50 times a second. The arm is simulated here in closed loop with the physics
# of `simulate_arm` (semi-implicit steps of 1 ms, each motor seeing its command `delay`
# late, with friction smoothed wider and the policy's limit smooth, to keep the cost trainable), and Levenberg-Marquardt fits the 36 weights to the tracking error, with the
# Jacobian from ForwardDiff. Writes hardware/policy/learned_gradient_<values>.csv. Given several
# sets of values (results names or toml paths), it trains one policy on all of them, each
# set driving its share of the training sequences, and writes learned_gradient_NAME.csv.

using ActuatorID
using LinearAlgebra: Diagonal
using Printf
using Random

const RATE, STEP, AMPLITUDE, REACH = 50, 0.001, 0.2, 0.3
const SMOOTHING = parse(Float64, get(ENV, "SMOOTHING", "0.2"))  # rad/s; the model's 0.05 makes the cost too rough to train on
const LENGTH = parse(Float64, get(ENV, "LENGTH", "1.5"))  # s per training sequence
const SCALE = [0.2, 2.0, 0.2, 0.2, 1.0, 1.0]
names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
offset = ([2047, 1400, 2500, 2047, 2047, 2047] .- [2048, 2048, 2048, 2048, 2048, 1426]) .* (2pi / 4096)
arm, _ = load_arm(joinpath(@__DIR__, "..", "validation", "data", "arm", "arm.toml"))
values = get(ARGS, 1, "so101_calibrated_mixed")
sources = length(ARGS) > 1 ? ARGS[2:end] : [values]
# "values@0.25": the same values, the arm holding 0.25 kg in the gripper (as hardware/replay_mujoco.py)
function member(source)
    file, mass = occursin('@', source) ? (split(source, '@')[1], parse(Float64, split(source, '@')[2])) : (source, 0.0)
    _, servos = load_servos(endswith(file, ".toml") ? file : joinpath(@__DIR__, "results", "$file.toml"))
    return (mass > 0 ? with_payload(arm, mass; link = 5, at = [0.0, 0.0, -0.08]) : arm, servos)
end
fleet = member.(sources)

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
function rollout(weights::AbstractMatrix{T}, (arm, servos), path, rate) where {T}
    ticks = size(path, 1)
    q, v = T.(offset .+ path[1, :]), zeros(T, 6)  # the arm starts on the target
    commands = zeros(T, ticks, 6)
    last_q, last_action = copy(q), zeros(T, 6)
    residuals = T[]
    per_tick = round(Int, 1 / (RATE * STEP))
    for k in 1:ticks
        angles = q .- offset
        speed = k == 1 ? zeros(T, 6) : (q .- last_q) .* RATE
        inputs = hcat(path[k, :] .- angles, speed, last_action, angles, rate[k, :], ones(6)) ./ SCALE'
        # a smooth limit for training: a hard clip has no slope once it bites, which stalls the
        # search; the robot side clips hard, the same where the policy stays inside REACH
        action = REACH .* tanh.(vec(sum(weights .* inputs; dims = 2)) ./ REACH)
        append!(residuals, path[k, :] .- angles)
        k > 1 && append!(residuals, sqrt(0.05) .* (action .- last_action))
        commands[k, :] = path[k, :] .+ action .+ offset  # the targets stay well inside REACH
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
                           s.friction * tanh(v[i] / SMOOTHING)
                slope = s.friction * (1 - tanh(v[i] / SMOOTHING)^2) / SMOOTHING
                # kv always in the implicit part: switching it off at the limit, as simulate_arm
                # does, makes the cost jump and the gradient useless on arms that saturate often
                resist[i] = s.armature + STEP * (s.damping + slope + s.kv)
            end
            inertia = mass_matrix(arm, q) + Diagonal(resist)
            v = v .+ STEP .* (inertia \ (drive .- bias_forces(arm, q, v)))
            q = q .+ STEP .* v
        end
    end
    return residuals
end

# six sequences of 4 s for one arm; with several, two per arm
# short windows cut from past the ease-in of longer paths: the gradient of a long closed-loop
# rollout grows too rough to follow, so 24 s of targets go in as windows of LENGTH s, each
# from the target at its start, spread over the arms
function window(k)
    path, rate = targets(k, 2 + LENGTH)
    keep = 2RATE+1:size(path, 1)
    return path[keep, :], rate[keep, :]
end
episodes = [(fleet[mod1(k, length(fleet))], window(k)...) for k in 1:max(round(Int, 24 / LENGTH), 2 * length(fleet))]
function residual(x)
    parts = fetch.([Threads.@spawn rollout(reshape(x, 6, 6), e...) for e in episodes])
    return reduce(vcat, parts)
end
cost(x) = sum(abs2, residual(x)) / length(residual(x))
# START=file.csv starts from an earlier policy, e.g. one arm's, instead of no policy
x0 = haskey(ENV, "START") ? vec(reduce(vcat, [parse.(Float64, split(l, ","))' for l in eachline(ENV["START"])])) : zeros(36)
@printf("no policy: %.1f mrad RMS on the training sequences\n", 1000 * sqrt(cost(x0)))
seconds = @elapsed x, _, converged = ActuatorID.levenberg_marquardt(residual, x0; iterations = 60, max_step = 0.5)
@printf("trained in %.0f s (%s): %.1f mrad RMS on the training sequences\n", seconds, converged ? "converged" : "60 iterations",
    1000 * sqrt(cost(x)))
out = joinpath(@__DIR__, "policy", "learned_gradient_$values.csv")
open(out, "w") do io
    for row in eachrow(reshape(x, 6, 6))
        println(io, join((@sprintf("%.10g", w) for w in row), ","))
    end
end
println("wrote $out")
