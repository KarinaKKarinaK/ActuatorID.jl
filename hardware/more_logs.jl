# Does a fit on more, more varied logs predict the arm better? Both SO-101 arms.
#
#   julia --project -t 4 hardware/more_logs.jl > hardware/results/more_logs.md
#
# Each arm is fitted on 3 logs (one pose) and on 6 (three poses, more kinds of move), and
# scored on the same held-out logs, none in either fit. The follower is scored on the second
# day's logs and five teleoperation runs; the leader on the logs of its campaign in no fit.
# Acceleration limit as fit_acceleration chose it: 39 rad/s^2 on the follower, none on the leader.

using ActuatorID
using Printf

root = joinpath(@__DIR__, "..")
names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
zero = [2048, 2048, 2048, 2048, 2048, 1426]
poses = Dict("mid" => [2047, 1400, 2500, 2047, 2047, 2047], "high" => [2047, 1700, 2200, 2047, 2047, 2047],
    "side" => [2500, 1400, 2500, 2300, 2047, 2047])
arm, _ = load_arm(joinpath(root, "validation", "data", "arm", "arm.toml"))
function absolute(path)
    pose = occursin("teleop", path) ? "mid" : split(basename(path), "_")[2]
    offset = (poses[pose] .- zero) .* (2pi / 4096)
    log = load_log_matrix(path, names)
    return (; t = log.t, commands = log.commands .+ offset', angles = log.angles .+ offset')
end
h(folder, name) = joinpath(root, "hardware", folder, name * ".csv")
arms = [
    ("follower", 254 * 100 * 2pi / 4096,
     [h("logs_arm", "so101_mid_small"), h("logs_arm", "so101_mid_big"), h("logs_teleop", "so101_teleop1")],
     [h("logs_arm", "so101_high_big"), h("logs_arm", "so101_side_big"), h("logs_arm", "so101_mid_random1")],
     vcat(sort(readdir(joinpath(root, "hardware", "logs_arm2"); join = true)), [h("logs_teleop", "so101_teleop$k") for k in 2:6])),
    ("leader", nothing,
     [h("logs_leader", "so101leader_mid_$m") for m in ("small", "big", "random1")],
     [h("logs_leader", "so101leader_$m") for m in ("high_big", "side_big", "high_random1")],
     nothing),
]
# SOLVER=stick_slip ARMS=leader: the stick-slip solver, one arm only
const SOLVER = Symbol(get(ENV, "SOLVER", "semi_implicit"))
filter!(a -> get(ENV, "ARMS", "") == "" || a[1] in split(ENV["ARMS"], ","), arms)
tag = SOLVER == :semi_implicit ? "" : "_$(SOLVER)"
# DRIVE=hardware/results/x_drive_gain.toml: the hobby-servo motor, torque falling with speed (drive_gain in fit_arm)
drive = haskey(ENV, "DRIVE") ? (g = Dict(j["name"] => j["drive_gain"] for j in ActuatorID.TOML.parsefile(ENV["DRIVE"])["joint"]); [g[n] for n in names]) : nothing
drive === nothing || (tag *= "_drive")
_, start = load_servos(joinpath(root, "hardware", "results", "so101_calibrated.toml"))
println("Fits on 3 and on 6 logs, scored on the same held-out logs (`hardware/more_logs.jl`). mrad RMS, five joints.\n")
println("| Arm | Held-out logs | Fitted on 3 logs | Fitted on 6 logs |\n|---|---|---|---|")
for (label, acc, three, more, test) in arms
    six = vcat(three, more)
    test = something(test, filter(p -> !(p in six), sort(filter(endswith(".csv"), readdir(joinpath(root, "hardware", "logs_leader"); join = true))) |> ps -> filter(p -> occursin("so101leader_", p), ps)))
    held = absolute.(test)
    cells = map((three, six)) do files
        r = fit_arm(arm, absolute.(files); start, hold = true, solver = SOLVER, tie_armature = true, iterations = 100, window = 10.0, acceleration = acc, drive_gain = drive)
        save_servos(joinpath(root, "hardware", "results", "$(label == "leader" ? "so101leader" : "so101")_calibrated_$(length(files))logs$(acc === nothing ? "" : "_ramp")$tag.toml"), names, r.servos)
        sq, n = 0.0, 0
        for log in held
            m = simulate_arm(arm, r.servos, log.t, log.commands; angles0 = log.angles[1, :], hold = true, solver = SOLVER, acceleration = acc, drive_gain = drive)
            sq += sum(abs2, m[:, 1:5] .- log.angles[:, 1:5]); n += length(log.angles[:, 1:5])
        end
        1000 * sqrt(sq / n)
    end
    @printf("| %s | %d | %.1f | %.1f |\n", label, length(held), cells...)
    flush(stdout)
end
