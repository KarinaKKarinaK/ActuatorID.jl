# Does a position gain that falls with the gravity torque cover the empty and the loaded SO-101?
#
#   julia --project -t 4 hardware/calibrate_so101_load_gain.jl    # the Julia section of hardware/results/so101_load_gain.md
#
# Same five training logs and the same held-out tests as hardware/calibrate_so101_loads.jl.
# Every fit starts from the values fitted on the empty arm (so101_calibrated.toml). Fitted
# once with one gain per joint, as in so101_loads.md, and once with `kp_load` free too:
# the gain in use is then kp * exp(-kp_load * |gravity torque|). All errors are from the
# simulator of this package with solver = :semi_implicit. Writes nothing but stdout.

using ActuatorID
using Printf

root = joinpath(@__DIR__, "..")
names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
zero = [2048, 2048, 2048, 2048, 2048, 1426]
poses = Dict("mid" => [2047, 1400, 2500, 2047, 2047, 2047], "high" => [2047, 1700, 2200, 2047, 2047, 2047],
    "side" => [2500, 1400, 2500, 2300, 2047, 2047])
arm, _ = load_arm(joinpath(root, "validation", "data", "arm", "arm.toml"))
heavy = with_payload(arm, 0.25; link = 5, at = [0.0, 0.0, -0.08])
light = with_payload(arm, 0.068; link = 5, at = [0.0, 0.0, -0.08])

function absolute(folder, name; payload = nothing)
    pose = occursin("teleop", name) ? "mid" : split(name, "_")[1]
    offset = (poses[pose] .- zero) .* (2pi / 4096)
    log = load_log_matrix(joinpath(root, "hardware", folder, "so101_$name.csv"), names)
    return (; t = log.t, commands = log.commands .+ offset', angles = log.angles .+ offset', arm = payload)
end
moves = ["small", "steps1", "steps2", "big"]
empty_train = [absolute("logs_arm", "mid_small"), absolute("logs_arm", "mid_big"), absolute("logs_teleop", "teleop1")]
train = vcat(empty_train, [absolute("logs_payload250", "mid_small"; payload = heavy), absolute("logs_payload250", "mid_steps1"; payload = heavy)])
tests = [
    "250 g payload, 3 logs" => [absolute("logs_payload250", n; payload = heavy) for n in ("mid_steps2", "mid_random1", "mid_random2")],
    "66 to 70 g payload, 2 logs" => [absolute("logs_payload", n; payload = light) for n in ("mid_small", "mid_steps2")],
    "empty, step moves, 40 logs" => [absolute(folder, "$(pose)_$move") for (folder, seeds) in ("logs_arm" => 1:3, "logs_arm2" => 4:6)
                                     for pose in ("mid", "high", "side") for move in vcat(moves, ["random$k" for k in seeds])
                                     if !(folder == "logs_arm" && pose == "mid" && move in ("small", "big"))],
    "empty, teleoperation, 5 runs" => [absolute("logs_teleop", "teleop$k") for k in 2:6],
]

function errors(servos, logs)
    total = zeros(5)
    for log in logs
        model = simulate_arm(something(log.arm, arm), servos, log.t, log.commands; angles0 = log.angles[1, :], hold = true, solver = :semi_implicit)
        total .+= [1000 * sqrt(sum(abs2, model[:, i] .- log.angles[:, i]) / length(log.t)) for i in 1:5] ./ length(logs)
    end
    return total
end

_, empty_only = load_servos(joinpath(root, "hardware", "results", "so101_calibrated.toml"))
with_load = (ActuatorID.DEFAULT_FREE..., :kp_load)
fit(logs, free) = (@elapsed r = fit_arm(arm, logs; start = empty_only, free, hold = true, solver = :semi_implicit,
                                         tie_armature = true, iterations = 100, window = 10.0)) => r
runs = [
    "fitted with payload logs, one gain" => fit(train, ActuatorID.DEFAULT_FREE),
    "fitted with payload logs, kp_load free" => fit(train, with_load),
    "fitted on the empty arm (3 logs), kp_load free" => fit(empty_train, with_load),
]

println("Load-dependent position gain on the SO-101 (hardware/calibrate_so101_load_gain.jl).")
for (label, (seconds, r)) in runs
    @printf("- %s: %.0f s, %s\n", label, seconds, r.converged ? "converged" : "not converged")
end
println("\nErrors in mrad RMS against the real arm, on logs in no fit.\n")
println("| Test | Values | ", join(names[1:5], " | "), " | five joints |")
println("|---|---|", "---|"^6)
sets = vcat(["fitted on the empty arm (so101_calibrated.toml)" => empty_only], [label => r.servos for (label, (_, r)) in runs])
for (label, logs) in tests, (kind, servos) in sets
    e = errors(servos, logs)
    println("| ", label, " | ", kind, " | ", join((@sprintf("%.1f", x) for x in e), " | "), @sprintf(" | %.1f |", sqrt(sum(abs2, e) / 5)))
end
for (label, (_, r)) in runs[2:3]
    println("\n", label, ":\n")
    println("| Joint | kp | kp_load, 1/(N m) | ± | kv | damping | frictionloss | forcerange | delay, ms | armature |")
    println("|---|---|---|---|---|---|---|---|---|---|")
    for (name, s, e) in zip(names, r.servos, r.stderr)
        @printf("| %s | %.1f | %.3f | %.3f | %.2f | %.3f | %.3f | %.2f | %.1f | %.4f |\n", name, s.kp, s.kp_load, e.kp_load, s.kv, s.damping, s.friction, s.limit, 1000 * s.delay, s.armature)
    end
end
