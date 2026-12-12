# Refit the arm's values on logs of the arm running a policy, real or simulated.
#
#   julia --project -t 4 hardware/refit_policy.jl OUT.toml START LOG.csv [LOG.csv ...]
#
# START is a results name or toml path, the values the fit starts from. The logs are in the
# format of hardware/log_feetech_arm.py at the mid pose (angles relative to it). Part of a
# refit round, hardware/refit_round.sh: run the policy, refit, train it again.

using ActuatorID
using Printf

names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
offset = ([2047, 1400, 2500, 2047, 2047, 2047] .- [2048, 2048, 2048, 2048, 2048, 1426]) .* (2pi / 4096)
arm, _ = load_arm(joinpath(@__DIR__, "..", "validation", "data", "arm", "arm.toml"))
out, start = ARGS[1], ARGS[2]
_, first = load_servos(endswith(start, ".toml") ? start : joinpath(@__DIR__, "results", "$start.toml"))
logs = map(ARGS[3:end]) do path
    log = load_log_matrix(path, names)
    (; t = log.t, commands = log.commands .+ offset', angles = log.angles .+ offset')
end
# the servos' acceleration limit, 39 rad/s^2 on the SO-101 unless ACCELERATION says otherwise (0: none)
acceleration = parse(Float64, get(ENV, "ACCELERATION", string(254 * 100 * 2pi / 4096)))
seconds = @elapsed r = fit_arm(arm, logs; start = first, hold = true, solver = :semi_implicit, tie_armature = true,
                               iterations = 50, window = 6.0, acceleration = acceleration > 0 ? acceleration : nothing)
@printf("refit on %d logs in %.0f s (%s), error left %.1f mrad\n", length(logs), seconds,
        r.converged ? "converged" : "not converged", 1000 * sqrt(sum(abs2, r.rmse) / 6))
save_servos(out, names, r.servos)
