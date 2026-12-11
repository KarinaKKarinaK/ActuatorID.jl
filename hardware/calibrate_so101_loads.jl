# One set of actuator values for an SO-101 with and without something in its gripper.
#
#   julia --project -t auto hardware/calibrate_so101_loads.jl > hardware/results/so101_loads.md
#
# hardware/calibrate_so101.jl fits two logs of the empty arm. With one load the position
# gain trades against other values, and the result is too stiff: with 250 g in the
# gripper the real joints sag far more than it predicts. Here the fit also sees two logs
# with that payload and a minute of teleoperation, and is scored on logs it did not see:
# the rest of the 250 g logs, logs with a 66 to 70 g payload, step moves in three poses
# and teleoperated motion. All errors are from the simulator of this package.

using ActuatorID
using Printf

root = joinpath(@__DIR__, "..")
names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
zero = [2048, 2048, 2048, 2048, 2048, 1426]                 # count at the model's zero angle
poses = Dict("mid" => [2047, 1400, 2500, 2047, 2047, 2047], "high" => [2047, 1700, 2200, 2047, 2047, 2047],
    "side" => [2500, 1400, 2500, 2300, 2047, 2047])
arm, _ = load_arm(joinpath(root, "validation", "data", "arm", "arm.toml"))
# the payload sits in the jaws, about 8 cm along the gripper from the wrist roll joint (estimated, not measured)
heavy = with_payload(arm, 0.25; link = 5, at = [0.0, 0.0, -0.08])
light = with_payload(arm, 0.068; link = 5, at = [0.0, 0.0, -0.08])

function absolute(folder, name; payload = nothing)
    pose = occursin("teleop", name) ? "mid" : split(name, "_")[1]
    offset = (poses[pose] .- zero) .* (2pi / 4096)
    log = load_log_matrix(joinpath(root, "hardware", folder, "so101_$name.csv"), names)
    return (; t = log.t, commands = log.commands .+ offset', angles = log.angles .+ offset', arm = payload)
end
moves = ["small", "steps1", "steps2", "big"]
train = [absolute("logs_arm", "mid_small"), absolute("logs_arm", "mid_big"), absolute("logs_teleop", "teleop1"),
    absolute("logs_payload250", "mid_small"; payload = heavy), absolute("logs_payload250", "mid_steps1"; payload = heavy)]
tests = [
    "250 g payload, 3 logs" => [absolute("logs_payload250", n; payload = heavy) for n in ("mid_steps2", "mid_random1", "mid_random2")],
    "66 to 70 g payload, 2 logs" => [absolute("logs_payload", n; payload = light) for n in ("mid_small", "mid_steps2")],
    "empty, step moves, 40 logs" => [absolute(folder, "$(pose)_$move") for (folder, seeds) in ("logs_arm" => 1:3, "logs_arm2" => 4:6)
                                     for pose in ("mid", "high", "side") for move in vcat(moves, ["random$k" for k in seeds])
                                     if !(folder == "logs_arm" && pose == "mid" && move in ("small", "big"))],
    "empty, teleoperation, 5 runs" => [absolute("logs_teleop", "teleop$k") for k in 2:6],
]

# error per joint in mrad RMS, mean over the logs; the gripper is left out, it only holds
function errors(servos, logs)
    total = zeros(5)
    for log in logs
        model = simulate_arm(something(log.arm, arm), servos, log.t, log.commands; angles0 = log.angles[1, :], hold = true, solver = :semi_implicit)
        total .+= [1000 * sqrt(sum(abs2, model[:, i] .- log.angles[:, i]) / length(log.t)) for i in 1:5] ./ length(logs)
    end
    return total
end

_, empty_only = load_servos(joinpath(root, "hardware", "results", "so101_calibrated.toml"))
seconds = @elapsed result = fit_arm(arm, train; start = empty_only, hold = true, solver = :semi_implicit, tie_armature = true,
    iterations = 100, window = 10.0)
save_servos(joinpath(root, "hardware", "results", "so101_calibrated_loads.toml"), names, result.servos)

println("One set of values for the empty and the loaded arm (hardware/calibrate_so101_loads.jl).")
@printf("Fit of %d logs: %.0f s, %s. Errors in mrad RMS against the real arm, on logs in no fit.\n\n", length(train), seconds,
    result.converged ? "converged" : "not converged")
println("| Test | Values | ", join(names[1:5], " | "), " | five joints |")
println("|---|---|", "---|"^6)
for (label, logs) in tests, (kind, servos) in ("fitted on the empty arm" => empty_only, "fitted with payload logs" => result.servos)
    e = errors(servos, logs)
    println("| ", label, " | ", kind, " | ", join((@sprintf("%.1f", x) for x in e), " | "), @sprintf(" | %.1f |", sqrt(sum(abs2, e) / 5)))
end
println("\n| Joint | kp, empty arm only | kp, with payload logs | kv | damping | frictionloss | forcerange | delay, ms | armature |")
println("|---|---|---|---|---|---|---|---|---|")
for (name, before, s) in zip(names, empty_only, result.servos)
    @printf("| %s | %.1f | %.1f | %.2f | %.3f | %.3f | %.2f | %.1f | %.4f |\n", name, before.kp, s.kp, s.kv, s.damping, s.friction, s.limit, 1000 * s.delay, s.armature)
end
