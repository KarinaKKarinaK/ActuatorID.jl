# Fit the logs recorded on a real SO-101 (Feetech STS3215 servos, 2026-12-10) and
# check every result on logs the fit never saw.
#
#   julia --project -t auto hardware/fit_so101.jl
#
# hardware/campaign.sh recorded six moves per joint, the other joints held in place
# (the logs named big, half, slow and random; those named 1, 2, ... are earlier small moves).
# Each model is fitted on three of them (big steps with a sine sweep, the same at half
# size, a slow sweep) and has to predict the other three: a repeat of the big move and
# two moves of random steps. The tables show the error of those predictions.
#
# The servo's own controller is stiff: the joint follows a new target like a first
# order lag, and a position log then shows the ratio kv / k (a time constant) but not
# k and kv on their own. The "stiff" models therefore fix k at a large value.

using ActuatorID
using Printf

const K = 1e5
folder = joinpath(@__DIR__, "logs")
joints = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
loaded = ("shoulder_lift", "elbow_flex", "wrist_flex")      # joints that carry a gravity load
train, test = ("big1", "half", "slow"), ("big2", "random1", "random2")
stiff = (:kv, :b, :c, :limit, :delay, :deadband)
models = [
    "six motor values" => (nothing, ServoParams(; k = 1.0)),
    "stiff, deadband" => (stiff, ServoParams(; k = K)),
    "stiff, deadband, motion profile" => ((stiff..., :profile_acceleration, :profile_speed), ServoParams(; k = K)),
]
logs(joint, names) = [load_log(joinpath(folder, "so101_$(joint)_$name.csv")) for name in names]
rms(values) = 1000 * sqrt(sum(abs2, values) / length(values))

function fitted(logs, joint, free, fixed)
    gravity = joint in loaded
    free === nothing && return fit(logs; hold = true, gravity)
    return fit(logs; hold = true, fixed, free = gravity ? (free..., :gravity_sin, :gravity_cos) : free)
end

miss(result, log) = rms(simulate(result.params, log.t, log.command; angle0 = log.angle[1], hold = true) .- log.angle)

println("Prediction error on three moves left out of the fit, mrad RMS (one encoder count is 1.53 mrad).")
println("\"No model\" is a simulator that assumes the joint is where it was told to be.\n")
println("| Joint | No model | ", join(first.(models), " | "), " |")
println("|---|---|", "---|"^length(models))
results = Dict()
for joint in joints
    seen, unseen = logs(joint, train), logs(joint, test)
    naive = sum(rms(log.command .- log.angle) for log in unseen) / length(unseen)
    cells = map(models) do (name, (free, fixed))
        results[(joint, name)] = result = fitted(seen, joint, free, fixed)
        results[(joint, name, :errors)] = [miss(result, log) for log in unseen]
        @sprintf("%.2f", sum(results[(joint, name, :errors)]) / length(unseen))
    end
    @printf("| %s | %.1f | %s |\n", joint, naive, join(cells, " | "))
    flush(stdout)
end

best = "stiff, deadband, motion profile"
println("\nModel \"$best\", each left-out move on its own, mrad RMS\n")
println("| Joint | ", join(test, " | "), " |")
println("|---|", "---|"^length(test))
for joint in joints
    println("| ", joint, " | ", join((@sprintf("%.2f", e) for e in results[(joint, best, :errors)]), " | "), " |")
end

println("\nFitted values, model \"$best\"\n")
println("| Joint | Time constant, ms | Acceleration limit, rad/s² | Delay, ms | Deadband, mrad | Profile acceleration, rad/s² | Profile speed, rad/s | Error left, mrad |")
println("|---|---|---|---|---|---|---|---|")
for joint in joints
    r = results[(joint, best)]
    p, e = r.params, r.stderr
    @printf("| %s | %.1f ± %.1f | %.1f ± %.1f | %.1f ± %.1f | %.1f ± %.1f | %.1f ± %.1f | %.2f ± %.2f | %.2f |\n", joint,
        1000 * p.kv / K, 1000 * e.kv / K, p.limit, e.limit, 1000 * p.delay, 1000 * e.delay, 1000 * p.deadband, 1000 * e.deadband,
        p.profile_acceleration, e.profile_acceleration, p.profile_speed, e.profile_speed, 1000 * r.rmse)
end

# the same move recorded separately: do the values repeat within their error bars?
println("\nThe same move recorded twice (big1, big2), fitted separately, model \"stiff, deadband\"\n")
println("| Joint | Time constant, ms | | Delay, ms | |")
println("|---|---|---|---|---|")
for joint in joints
    a, b = (fitted([log], joint, stiff, ServoParams(; k = K)) for log in logs(joint, ("big1", "big2")))
    @printf("| %s | %.1f ± %.1f | %.1f ± %.1f | %.1f ± %.1f | %.1f ± %.1f |\n", joint,
        1000 * a.params.kv / K, 1000 * a.stderr.kv / K, 1000 * b.params.kv / K, 1000 * b.stderr.kv / K,
        1000 * a.params.delay, 1000 * a.stderr.delay, 1000 * b.params.delay, 1000 * b.stderr.delay)
end

# the first, small moves (steps of up to 9 degrees): fit one log, predict its repeat
println("\nSmall moves: fitted on one log, scored on the other, model \"$best\", mrad RMS\n")
println("| Joint | Prediction error |")
println("|---|---|")
free, fixed = last(models[end])
for joint in joints
    pair = logs(joint, ("1", "2"))
    errors = [miss(fitted([pair[i]], joint, free, fixed), pair[3-i]) for i in 1:2]
    @printf("| %s | %.2f |\n", joint, sum(errors) / 2)
end

println("\nWrist roll, the same small move recorded three times, model \"stiff, deadband\"\n")
println("| Time constant, ms | Delay, ms |")
println("|---|---|")
for log in logs("wrist_roll", ("1", "2", "3"))
    r = fitted([log], "wrist_roll", stiff, ServoParams(; k = K))
    @printf("| %.1f ± %.1f | %.1f ± %.1f |\n", 1000 * r.params.kv / K, 1000 * r.stderr.kv / K, 1000 * r.params.delay, 1000 * r.stderr.delay)
end
report(joinpath(@__DIR__, "results", "so101_wrist_roll.html"), logs("wrist_roll", ("1",))[1], fitted(logs("wrist_roll", ("1",)), "wrist_roll", stiff, ServoParams(; k = K)))
