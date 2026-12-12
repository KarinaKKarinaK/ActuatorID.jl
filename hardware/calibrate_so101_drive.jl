# Does a servo's motor model, with the drive gain read off the logged load, predict the
# loaded SO-101 better than one torque limit per joint?
#
#   julia --project -t 4 hardware/calibrate_so101_drive.jl    # hardware/results/so101_drive.md
#
# Both models are fitted on the same three empty-arm logs (two step logs and one
# teleoperation run), from the values fitted on the empty arm, and scored on the same
# held-out tests as hardware/calibrate_so101_loads.jl. "Torque limit" clips the motor's whole
# torque at a fitted limit; "servo motor" clips only the drive, at kp / drive_gain with
# the gain from hardware/drive_gain.py, and lets the back-EMF act on top. All errors are
# from the simulator of this package with solver = :semi_implicit.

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

using TOML
gains = Dict(j["name"] => j["drive_gain"] for j in TOML.parsefile(joinpath(root, "hardware", "results", "so101_drive_gain.toml"))["joint"])
drive_gain = [gains[n] for n in names]

function errors(servos, logs; drive_gain = nothing)
    total = zeros(5)
    for log in logs
        model = simulate_arm(something(log.arm, arm), servos, log.t, log.commands; angles0 = log.angles[1, :], hold = true,
                             solver = :semi_implicit, drive_gain)
        total .+= [1000 * sqrt(sum(abs2, model[:, i] .- log.angles[:, i]) / length(log.t)) for i in 1:5] ./ length(logs)
    end
    return total
end

_, start = load_servos(joinpath(root, "hardware", "results", "so101_calibrated.toml"))
fit(logs; kwargs...) = (@elapsed r = fit_arm(arm, logs; start, hold = true, solver = :semi_implicit, tie_armature = true,
                                              iterations = 100, window = 10.0, kwargs...)) => r
runs = [
    "torque limit, empty arm" => (fit(empty_train), nothing),
    "servo motor, empty arm" => (fit(empty_train; drive_gain), drive_gain),
    "torque limit, with payload logs" => (fit(train), nothing),
    "servo motor, with payload logs" => (fit(train; drive_gain), drive_gain),
]
println("Servo motor model with the drive gain from the logged load (hardware/calibrate_so101_drive.jl).")
for (label, ((seconds, r), _)) in runs
    @printf("- %s: %.0f s, %s, error left %.1f mrad\n", label, seconds, r.converged ? "converged" : "not converged", 1000 * sqrt(sum(abs2, r.rmse) / 6))
end
println("\nErrors in mrad RMS against the real arm, on logs in no fit.\n")
println("| Test | Model, fitted on | ", join(names[1:5], " | "), " | five joints |")
println("|---|---|", "---|"^6)
for (label, logs) in tests, (kind, ((_, r), gain)) in runs
    e = errors(r.servos, logs; drive_gain = gain)
    println("| ", label, " | ", kind, " | ", join((@sprintf("%.1f", x) for x in e), " | "), @sprintf(" | %.1f |", sqrt(sum(abs2, e) / 5)))
end
println("\nServo motor, empty arm: the torque at full drive, kp / drive_gain, against the fitted torque limit\n")
println("| Joint | kp | drive gain, 1/rad | kp / drive gain, N m | torque limit fit, N m | kv |")
println("|---|---|---|---|---|---|")
for (name, s, l, g) in zip(names, runs[2][2][1][2].servos, runs[1][2][1][2].servos, drive_gain)
    @printf("| %s | %.1f | %.2f | %.2f | %.2f | %.2f |\n", name, s.kp, g, s.kp / g, l.limit, s.kv)
end
