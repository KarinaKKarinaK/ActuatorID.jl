# The fit `actuatorid-calibrate` makes, on sets of logs of the two SO-101 arms.
#
#   julia --project -t auto hardware/tool_fits.jl
#   python hardware/compare_tool_fits.py so101_new_calib.xml > hardware/results/tool_fits.md
#
# Writes hardware/results/so101*_fit_*.toml, from the neutral start of the Python package, with
# the acceleration limit chosen on the fitted logs, per joint if the servos differ. The
# so101*_tool_*.toml there are earlier fits of the same logs, kept as they were played on the arm.

using ActuatorID
using Printf

root = joinpath(@__DIR__, "..")
names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
zero_count = [2048, 2048, 2048, 2048, 2048, 1426]
poses = Dict("mid" => [2047, 1400, 2500, 2047, 2047, 2047], "high" => [2047, 1700, 2200, 2047, 2047, 2047],
    "side" => [2500, 1400, 2500, 2300, 2047, 2047])
arm, _ = load_arm(joinpath(root, "python", "actuatorid", "so101.toml"))
_, start = load_servos(joinpath(root, "python", "actuatorid", "so101_start.toml"))

# Angles from the model's zero. The recorder of the Python package writes them so; the older
# logs are relative to the pose in their name.
function absolute(path)
    log = load_log_matrix(joinpath(@__DIR__, path), names)
    occursin("logs_record", path) && return (; t = log.t, log.commands, log.angles)
    pose = occursin("teleop", path) ? "mid" : split(basename(path), "_")[2]
    offset = ((poses[pose] .- zero_count) .* (2pi / 4096))'
    return (; t = log.t, commands = log.commands .+ offset, angles = log.angles .+ offset)
end

moves = ["$(pose)_$move" for pose in ("mid", "high", "side") for move in ("steps", "random1")]
sets = [
    "so101_fit_record" => ["logs_record/follower_$m.csv" for m in moves],
    "so101_fit_6logs" => ["logs_arm/so101_mid_small.csv", "logs_arm/so101_mid_big.csv", "logs_teleop/so101_teleop1.csv",
        "logs_arm/so101_high_big.csv", "logs_arm/so101_side_big.csv", "logs_arm/so101_mid_random1.csv"],
    "so101leader_fit_2nd_day" => ["logs_leader2/so101leader_$(replace(m, "_" => "_big")).csv" for m in moves],
    "so101leader_fit_10logs" => ["logs_leader2/so101leader_$m.csv" for m in (replace.(moves, "_" => "_big")..., "mid_smallsteps",
        "high_smallsteps", "side_smallsteps", "mid_smallrandom4")],   # with small moves
]
for (name, files) in sets
    isempty(ARGS) || name in ARGS || continue
    logs = absolute.(files)
    seconds = @elapsed limit, result, _ = fit_acceleration(arm, logs; start, hold = true, solver = :semi_implicit,
        tie_armature = true, iterations = 40, window = 10.0)
    path = joinpath(@__DIR__, "results", "$name.toml")
    save_servos(path, names, result.servos)
    each = limit === nothing ? fill(Inf, length(arm)) : limit isa Number ? fill(limit, length(arm)) : limit
    joints = split(rstrip(read(path, String)), "\n\n")   # the limit goes next to the values, as the tool writes it
    write(path, join((isfinite(a) ? "$joint\nacceleration = $a" : joint for (joint, a) in zip(joints, each)), "\n\n") * "\n")
    @printf("%s: %.0f s, limit %s, %.1f mrad left on the fitted logs\n", name, seconds, limit, 1000 * sqrt(sum(abs2, result.rmse) / length(arm)))
end
