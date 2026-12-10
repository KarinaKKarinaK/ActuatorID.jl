# Fit the logs recorded on a real SO-101 (Feetech STS3215 servos at 7.4 V, 2026-12-10)
# and check every result on logs the fit never saw.
#
#   julia --project -t auto hardware/fit_so101.jl
#
# hardware/campaign.sh recorded six moves per joint, the other joints held in place
# (the logs named big, half, slow and random; those named 1, 2, ... are earlier small
# moves). Each model is fitted on three of them (big steps with a sine sweep, the same
# at half size, a slow sweep) and has to predict the other three: a repeat of the big
# move and two moves of random steps. Then the same fitted joints have to predict
# moves of the whole arm, all six joints at once (hardware/log_feetech_arm.py).

using ActuatorID
using Printf

folder = joinpath(@__DIR__, "logs")
joints = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
loaded = ("shoulder_lift", "elbow_flex", "wrist_flex")      # joints that carry a gravity load
train, test = ("big1", "half", "slow"), ("big2", "random1", "random2")
logs(joint, names) = [load_log(joinpath(folder, "so101_$(joint)_$name.csv")) for name in names]
rms(values) = 1000 * sqrt(sum(abs2, values) / length(values))
miss(result, log) = rms(simulate(result.params, log.t, log.command; angle0 = log.angle[1], hold = true) .- log.angle)
stiff(logs, joint) = fit(logs; hold = true, stiff = true, gravity = joint in loaded)

println("Prediction error on three moves left out of the fit, mrad RMS (one encoder count is 1.53 mrad).")
println("\"No model\" is a simulator that assumes the joint is where it was told to be.\n")
println("| Joint | No model | Six motor values | Stiff servo | big2 | random1 | random2 |")
println("|---|---|---|---|---|---|---|")
results = Dict()
for joint in joints
    seen, unseen = logs(joint, train), logs(joint, test)
    naive = sum(rms(log.command .- log.angle) for log in unseen) / length(unseen)
    plain = fit(seen; hold = true, gravity = joint in loaded)
    results[joint] = result = stiff(seen, joint)
    errors = [miss(result, log) for log in unseen]
    @printf("| %s | %.1f | %.2f | %.2f | %s |\n", joint, naive, sum(miss(plain, log) for log in unseen) / length(unseen),
        sum(errors) / length(errors), join((@sprintf("%.2f", e) for e in errors), " | "))
    flush(stdout)
end

println("\nFitted values of the stiff servo model\n")
println("| Joint | Time constant, ms | Acceleration limit, rad/s² | Top speed, rad/s | Delay, ms | Deadband, mrad | Error left, mrad |")
println("|---|---|---|---|---|---|---|")
for joint in joints
    r = results[joint]
    p, e = r.params, r.stderr
    lag, lag_error = time_constant(r)
    @printf("| %s | %.1f ± %.1f | %.1f ± %.1f | %.2f ± %.2f | %.1f ± %.1f | %.1f ± %.1f | %.2f |\n", joint, 1000 * lag, 1000 * lag_error,
        p.profile_acceleration, e.profile_acceleration, p.profile_speed, e.profile_speed, 1000 * p.delay, 1000 * e.delay,
        1000 * p.deadband, 1000 * e.deadband, 1000 * r.rmse)
end

# all six joints moving at once: each joint predicted by its own model from above
println("\nWhole-arm moves, every joint predicted by the model fitted on its single-joint logs, mrad RMS\n")
moves = ["small", "steps1", "steps2", "big"]
println("| Joint | ", join(moves, " | "), " |")
println("|---|", "---|"^length(moves))
arm = [load_log_matrix(joinpath(folder, "so101_arm_$move.csv"), joints) for move in moves]
for (i, joint) in enumerate(joints)
    cells = map(arm) do log
        model = simulate(results[joint].params, log.t, log.commands[:, i]; angle0 = log.angles[1, i], hold = true)
        @sprintf("%.2f", rms(model .- log.angles[:, i]))
    end
    println("| ", joint, " | ", join(cells, " | "), " |")
end
println("| no model, all joints | ", join((@sprintf("%.1f", rms(log.commands .- log.angles)) for log in arm), " | "), " |")

# the first, small moves (steps of up to 9 degrees): fit one log, predict its repeat
println("\nSmall moves: fitted on one log, scored on its repeat, mrad RMS\n")
println("| Joint | Prediction error |")
println("|---|---|")
for joint in joints
    pair = logs(joint, ("1", "2"))
    @printf("| %s | %.2f |\n", joint, sum(miss(stiff([pair[i]], joint), pair[3-i]) for i in 1:2) / 2)
    flush(stdout)
end

println("\nWrist roll, the same small move recorded three times and fitted separately\n")
println("| Time constant, ms | Delay, ms |")
println("|---|---|")
for log in logs("wrist_roll", ("1", "2", "3"))
    r = stiff([log], "wrist_roll")
    @printf("| %.1f ± %.1f | %.1f ± %.1f |\n", 1000 .* time_constant(r)..., 1000 * r.params.delay, 1000 * r.stderr.delay)
end
report(joinpath(@__DIR__, "results", "so101_wrist_roll.html"), logs("wrist_roll", ("big1",))[1], results["wrist_roll"])
