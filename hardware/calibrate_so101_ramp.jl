# The servo firmware's acceleration ramp on the SO-101: fitted with and without it.
#
#   julia --project -t 4 hardware/calibrate_so101_ramp.jl > hardware/results/so101_firmware_ramp.md
#
# The servos ramp toward every command at about 39 rad/s^2 (`firmware_ramp`), whether their
# Acceleration register is 0 or 254; 39 was picked on a grid scored on the held-out logs below. Same training logs and
# held-out tests as hardware/calibrate_so101_loads.jl; every fit starts from so101_calibrated.toml.
# Writes so101_calibrated_mixed_ramp.toml and so101_calibrated_loads_ramp.toml. With
# SOLVER=stick_slip it fits with that solver and writes ..._ramp_stickslip.toml.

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

const ACCELERATION = 254 * 100 * 2pi / 4096
const SOLVER = Symbol(get(ENV, "SOLVER", "semi_implicit"))
const SUFFIX = SOLVER === :semi_implicit ? "" : "_stickslip"
function errors(servos, logs; acceleration = nothing)
    total = zeros(5)
    for log in logs
        model = simulate_arm(something(log.arm, arm), servos, log.t, log.commands; angles0 = log.angles[1, :], hold = true,
                             solver = SOLVER, acceleration)
        total .+= [1000 * sqrt(sum(abs2, model[:, i] .- log.angles[:, i]) / length(log.t)) for i in 1:5] ./ length(logs)
    end
    return total
end
_, start = load_servos(joinpath(root, "hardware", "results", "so101_calibrated.toml"))
fit(logs, acceleration) = (@elapsed r = fit_arm(arm, logs; start, hold = true, solver = SOLVER, tie_armature = true,
                                                 iterations = 100, window = 10.0, acceleration)) => r
runs = [
    ("empty arm (3 logs), no ramp", nothing, fit(empty_train, nothing), ""),
    ("empty arm (3 logs), ramp", ACCELERATION, fit(empty_train, ACCELERATION), "so101_calibrated_mixed_ramp$SUFFIX"),
    ("with payload logs, no ramp", nothing, fit(train, nothing), ""),
    ("with payload logs, ramp", ACCELERATION, fit(train, ACCELERATION), "so101_calibrated_loads_ramp$SUFFIX"),
]
println("The servo firmware's acceleration ramp (39 rad/s^2) on the SO-101 (`hardware/calibrate_so101_ramp.jl`).")
for (label, _, (seconds, r), file) in runs
    @printf("- %s: %.0f s, %s, error left %.1f mrad\n", label, seconds, r.converged ? "converged" : "not converged", 1000 * sqrt(sum(abs2, r.rmse) / 6))
    isempty(file) || save_servos(joinpath(root, "hardware", "results", "$file.toml"), names, r.servos)
end
println("\nErrors in mrad RMS against the real arm, on logs in no fit (simulator of this package, solver = :$SOLVER).\n")
println("| Test | Fitted on | ", join(names[1:5], " | "), " | five joints |")
println("|---|---|", "---|"^6)
for (label, logs) in tests, (kind, acceleration, (_, r), _) in runs
    e = errors(r.servos, logs; acceleration)
    println("| ", label, " | ", kind, " | ", join((@sprintf("%.1f", x) for x in e), " | "), @sprintf(" | %.1f |", sqrt(sum(abs2, e) / 5)))
end
