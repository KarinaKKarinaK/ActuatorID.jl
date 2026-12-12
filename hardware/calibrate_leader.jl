# The SO-101 leader arm, a second robot with other gearboxes, fitted like the follower.
#
#   julia --project -t 4 hardware/calibrate_leader.jl     # writes hardware/results/so101leader_calibrated.toml
#
# Two logs at the mid pose (small and big moves, hardware/campaign_arm.sh with
# PREFIX=so101leader OUT=hardware/logs_leader), from the follower's fitted values, the
# acceleration limit chosen by fit_acceleration on these two logs only. The other 19 leader
# logs are kept out; hardware/compare_leader.py scores them in MuJoCo.

using ActuatorID
using Printf

root = joinpath(@__DIR__, "..")
names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
offset = ([2047, 1400, 2500, 2047, 2047, 2047] .- [2048, 2048, 2048, 2048, 2048, 1426]) .* (2pi / 4096)
arm, _ = load_arm(joinpath(root, "validation", "data", "arm", "arm.toml"))
# LOGS=small,big,random1 SUFFIX=_3logs fits on more of the leader's mid-pose logs
moves = split(get(ENV, "LOGS", "small,big"), ",")
suffix = get(ENV, "SUFFIX", "")
logs = map(moves) do move
    log = load_log_matrix(joinpath(root, "hardware", "logs_leader", "so101leader_mid_$move.csv"), names)
    (; t = log.t, commands = log.commands .+ offset', angles = log.angles .+ offset')
end
_, start = load_servos(joinpath(root, "hardware", "results", "so101_calibrated.toml"))
seconds = @elapsed chosen, r, tried = fit_acceleration(arm, logs; start, hold = true, solver = :semi_implicit, tie_armature = true, iterations = 100)
@printf("leader fit: %.0f s, %s; acceleration limit tried: %s -> %s\n", seconds, r.converged ? "converged" : "not converged",
        join([string(something(a, "none"), ": ", round(1000e; digits = 1), " mrad") for (a, e) in tried], ", "), something(chosen, "none"))
save_servos(joinpath(root, "hardware", "results", "so101leader_calibrated$suffix.toml"), names, r.servos)
open(joinpath(root, "hardware", "results", "so101leader_acceleration$suffix.txt"), "w") do io
    println(io, something(chosen, 0))
end
println("| Joint | kp | kv | damping | frictionloss | forcerange | delay, ms | armature |\n|---|---|---|---|---|---|---|---|")
for (n, s) in zip(names, r.servos)
    @printf("| %s | %.1f | %.2f | %.3f | %.3f | %.2f | %.1f | %.4f |\n", n, s.kp, s.kv, s.damping, s.friction, s.limit, 1000s.delay, s.armature)
end
