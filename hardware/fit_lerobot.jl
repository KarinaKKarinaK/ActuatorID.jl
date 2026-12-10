# Fit the joints of an arm from episodes of a LeRobot dataset and score the fit on
# episodes kept out.
#
#   python hardware/lerobot_to_csv.py file-000.parquet --episode 0 --units normalized --range-deg 200 \
#       --out ep0.csv --per-joint episodes/ep0          # and likewise ep1 ... ep5
#   julia --project -t auto hardware/fit_lerobot.jl episodes
#
# Fits episodes 0 to 3 and predicts 4 and 5. The errors are in mrad only as far as the
# range given to the converter is right; the time constant and the delay do not
# depend on it. The delay includes the time the recording loop takes to send a command.

using ActuatorID, Printf
D = ARGS[1]
rms(v) = 1000 * sqrt(sum(abs2, v) / length(v))
println("| Joint | No model | Fitted | Time constant, ms | Delay, ms |")
println("|---|---|---|---|---|")
for joint in ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
    logs = [load_log(joinpath(D, "ep$e", "$joint.csv")) for e in 0:5]
    r = fit(logs[1:4]; stiff = true, hold = true, gravity = joint in ("shoulder_lift", "elbow_flex", "wrist_flex"))
    naive = sum(rms(l.command .- l.angle) for l in logs[5:6]) / 2
    pred = sum(rms(simulate(r.params, l.t, l.command; angle0 = l.angle[1], hold = true) .- l.angle) for l in logs[5:6]) / 2
    lag, lag_error = time_constant(r)
    @printf("| %s | %.1f | %.1f | %.0f ± %.0f | %.0f ± %.0f |\n", joint, naive, pred, 1000lag, 1000lag_error, 1000r.params.delay, 1000r.stderr.delay)
end
