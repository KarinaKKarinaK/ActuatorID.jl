# The leader arm of an SO-101 fitted as a whole arm, on logs of hardware/campaign_leader.sh and seven
# whole-arm moves around the same pose. Its links are taken to be those of the follower,
# which is not exact: it has a handle where the follower has a gripper.
#
#   julia --project -t auto hardware/fit_leader_arm.jl > hardware/results/leader_arm.md

using ActuatorID, Printf
root = joinpath(@__DIR__, "..")
names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
offset = ([2159, 1425, 1743, 1374, 2007, 1800] .- [2048, 2048, 2048, 2048, 2048, 1426]) .* (2pi / 4096)
arm, _ = load_arm(joinpath(root, "validation", "data", "arm", "arm.toml"))
function absolute(name)
    log = load_log_matrix(joinpath(root, "hardware", "logs_leader", "leader_arm_$name.csv"), names)
    (; t = log.t, commands = log.commands .+ offset', angles = log.angles .+ offset')
end
train = absolute.(["small", "big", "random1"]); tests = absolute.(["steps1", "steps2", "random2", "random3"])
_, follower = load_servos(joinpath(root, "hardware", "results", "so101_calibrated_loads.toml"))
function score(label, servos)
    e = zeros(6)
    for log in tests
        model = simulate_arm(arm, servos, log.t, log.commands; angles0 = log.angles[1, :], hold = true, solver = :semi_implicit, step = 0.0005)
        e .+= [1000 * sqrt(sum(abs2, model[:, i] .- log.angles[:, i]) / length(log.t)) for i in 1:6] ./ length(tests)
    end
    @printf("%-28s %s | all %.1f\n", label, join((@sprintf("%5.1f", x) for x in e), " "), sqrt(sum(abs2, e) / 6))
end
println("Error on four whole-arm logs of the leader that are in no fit, mrad RMS: six joints, then all.\n")
none = zeros(6); for log in tests; none .+= [1000 * sqrt(sum(abs2, log.commands[:, i] .- log.angles[:, i]) / length(log.t)) for i in 1:6] ./ length(tests); end
@printf("%-28s %s | all %.1f\n", "no model", join((@sprintf("%5.1f", x) for x in none), " "), sqrt(sum(abs2, none) / 6))
score("follower's values", follower)
for (label, tie) in ("fitted, one armature" => true, "fitted, armature per joint" => false)
    start = [JointServo(; kp = s.kp, kv = s.kv, damping = s.damping, friction = max(s.friction, 0.05), limit = s.limit, delay = 0.012, armature = 0.008) for s in follower]
    seconds = @elapsed result = fit_arm(arm, train; start, hold = true, solver = :semi_implicit, step = 0.0005, tie_armature = tie, iterations = 100, window = 10.0)
    score(label * @sprintf(" (%.0f s)", seconds), result.servos)
    for (n, s) in zip(names, result.servos)
        @printf("    %-14s kp %.1f kv %.2f damping %.3f friction %.3f limit %.2f delay %.1f ms armature %.4f\n", n, s.kp, s.kv, s.damping, s.friction, s.limit, 1000s.delay, s.armature)
    end
end
