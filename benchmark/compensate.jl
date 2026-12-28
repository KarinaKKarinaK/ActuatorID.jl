# Feedforward compensation (`compensate`) in simulation: how much closer does the simulated arm follow
# a path with the compensated commands than with the path itself, in the model they were designed in
# and in a model fitted on another day?
#
#   julia --project -t 3 benchmark/compensate.jl > benchmark/results/compensate.md
#
# Day 1: library sts3215-follower (fitted 2026-12-15). Day 2: hardware/results/so101_calibrated_6logs_ramp.toml,
# the same follower fitted on six logs of an earlier day. Leader: the leader arm's fit of 2026-12-15, as a
# larger mismatch. Everything here is simulation, except the last table's "real arm" column, which is
# measured (hardware/policy_launch) and is there to show how far the simulation is
# from the arm.

using ActuatorID
using Printf
using Random

root = joinpath(@__DIR__, "..")
arm, _ = load_arm(joinpath(root, "python", "actuatorid", "so101.toml"))
names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
ramp_39 = 254 * 100 * 2pi / 4096   # the servos' acceleration register, rad/s^2

function values(path, default)
    _, servos = load_servos(path)
    joints = ActuatorID.TOML.parsefile(path)["joint"]
    return servos, [Float64(get(j, "acceleration", default)) for j in joints]
end
day1 = values(joinpath(root, "python", "actuatorid", "library", "sts3215-follower.toml"), Inf)
day2 = values(joinpath(root, "hardware", "results", "so101_calibrated_6logs_ramp.toml"), ramp_39)
leader = values(joinpath(root, "hardware", "logs_2026_12_15", "manual", "leader.toml"), Inf)

simulate((servos, acceleration), t, commands; angles0 = commands[1, :]) =
    simulate_arm(arm, servos, t, commands; angles0, hold = true, solver = :semi_implicit, acceleration)
mrad(e) = 1000 * sqrt(sum(abs2, e) / length(e))
track(model, t, commands, path) = mrad(simulate(model, t, commands; angles0 = path[1, :]) .- path)
design(model, t, path) = compensate(arm, model[1], t, path; acceleration = model[2], hold = true)

function columns(path, prefix)
    lines = filter(!isempty, strip.(readlines(path)))
    header = strip.(split(lines[1], ','))
    rows = [parse.(Float64, split(line, ',')) for line in lines[2:end]]
    get(i) = [row[i] for row in rows]
    return get(findfirst(==("t"), header)), reduce(hcat, [get(findfirst(==(prefix * n), header)) for n in names])
end

# model-frame angles of the mid pose, where the synthetic paths and the policy paths sit
mid = ([2047, 1400, 2500, 2047, 2047, 2047] .- [2048, 2048, 2048, 2048, 2048, 1426]) .* (2pi / 4096)

function synthetic(kind)
    t = collect(0:0.01:10.0)
    path = repeat(mid', length(t))
    for j in 1:5
        if kind == "steps, 0.2 rad every 1 s"
            path[:, j] .+= 0.2 .* (isodd.(floor.(Int, t .+ 0.2j)) .- 0.5)
        elseif kind == "sines, 0.3 rad at 1 Hz"
            path[:, j] .+= 0.3 .* sin.(2pi .* t .+ j)
        else  # fast moves: minimum-jerk 0.3 rad in 0.25 s, then a hold of 0.75 s
            s = clamp.(mod.(t .+ 0.15j, 1.0) ./ 0.25, 0, 1)
            up = isodd.(floor.(Int, t .+ 0.15j))
            blend = 10 .* s .^ 3 .- 15 .* s .^ 4 .+ 6 .* s .^ 5
            path[:, j] .+= 0.3 .* ifelse.(up, blend, 1 .- blend) .- 0.15
        end
    end
    return t, path
end

paths = Pair{String,Any}[]
for file in ("mid_random1", "high_random1", "side_random1", "mid_steps", "side_small", "mid_small")
    t, c = columns(joinpath(root, "hardware", "logs_2026_12_15", "manual", "follower_logs", "$file.csv"), "command_")
    keep = t .<= 10.0
    push!(paths, "log $file (commands, first 10 s)" => (t[keep] .- t[1], c[keep, :]))
end
for kind in ("steps, 0.2 rad every 1 s", "sines, 0.3 rad at 1 Hz", "fast moves, 0.3 rad in 0.25 s")
    push!(paths, kind => synthetic(kind))
end

println("# Feedforward compensation in simulation\n")
println("`benchmark/compensate.jl`, `julia --project -t 3`. Tracking error to the path, all joints, mrad RMS. ",
        "\"raw\" sends the path itself as the commands; \"compensated\" sends `compensate`'s commands, designed in the ",
        "day 1 model (library `sts3215-follower`). The columns after the first pair play the same commands in a model ",
        "fitted on another day (day 2) and on the leader arm: what a model error does to the gain.\n")
println("| Path | samples | raw, day 1 | compensated, day 1 | raw, day 2 | compensated, day 2 | raw, leader | compensated, leader | time, s |")
println("|---|---|---|---|---|---|---|---|---|")
totals = zeros(6)
for (name, (t, path)) in paths
    design(day1, t, path)  # compile once, untimed
    seconds = @elapsed result = design(day1, t, path)
    row = [track(day1, t, path, path), track(day1, t, result.commands, path), track(day2, t, path, path),
           track(day2, t, result.commands, path), track(leader, t, path, path), track(leader, t, result.commands, path)]
    totals .+= row .^ 2
    @printf("| %s | %d | %.1f | %.1f | %.1f | %.1f | %.1f | %.1f | %.1f |\n", name, length(t), row..., seconds)
end
@printf("| all paths (RMS) | | %.1f | %.1f | %.1f | %.1f | %.1f | %.1f | |\n", sqrt.(totals ./ length(paths))...)

# Iterative learning control as hardware/sim_to_real_policy.py runs it in MuJoCo (40 rounds, each adds the
# error shifted earlier by the joint's lag, halving the gain of a joint a round makes worse), here in the same
# simulator as compensate so that only the method differs.
function ilc(model, t, path; rounds = 40, amplitude = 0.2)
    response = simulate(model, t, path; angles0 = path[1, :])
    N, n = size(path)
    lead = [1 + argmin([sum(abs2, response[k+1:end, j] .- path[1:N-k, j]) / (N - k) for k in 0:29]) for j in 1:n]
    best, gain = copy(path), fill(0.5, n)
    error = path .- simulate(model, t, best; angles0 = path[1, :])
    score = vec(sqrt.(sum(abs2, error; dims = 1) ./ N))
    for _ in 1:rounds
        trial = copy(best)
        for j in 1:n
            trial[1:N-lead[j], j] .+= gain[j] .* error[1+lead[j]:N, j]
        end
        trial = clamp.(trial, mid' .- amplitude .- 0.1, mid' .+ amplitude .+ 0.1)
        e = path .- simulate(model, t, trial; angles0 = path[1, :])
        s = vec(sqrt.(sum(abs2, e; dims = 1) ./ N))
        for j in 1:n
            if s[j] < score[j]
                best[:, j], score[j], error[:, j] = trial[:, j], s[j], e[:, j]
            else
                gain[j] /= 2
            end
        end
    end
    return best
end

folder = joinpath(root, "hardware", "policy_launch")
t, reference = columns(joinpath(folder, "reference.csv"), "command_")
path = reference .+ mid'
_, mujoco_ilc = columns(joinpath(folder, "commands_actuatorid_6logs.csv"), "command_")
function real_error(name)
    runs = filter(f -> occursin(Regex("^real_$(name)_[0-9]+\\.csv\$"), f), readdir(folder))
    errors = map(runs) do f
        tr, angles = columns(joinpath(folder, f), "angle_")
        mrad(angles .- reduce(hcat, [[ActuatorID.value_at(t, view(reference, :, j), x) for x in tr] for j in 1:6]))
    end
    return @sprintf("%.1f (%d runs)", sum(errors) / length(errors), length(runs))
end

seconds_ilc = @elapsed ilc_day2 = ilc(day2, t, path)
seconds_comp = @elapsed comp_day2 = design(day2, t, path).commands
ilc_day1, comp_day1 = ilc(day1, t, path), design(day1, t, path).commands
println("\n## Against iterative learning control, on the path played on the real arm\n")
println("The reference path of `hardware/sim_to_real_policy.py` (12 s of minimum-jerk moves, 100 Hz, mid pose). ",
        "Commands designed in one model and played in each simulator, mrad RMS. \"ILC\" is that script's method ported to ",
        "this simulator; \"ILC in MuJoCo\" is the file the real arm played (`commands_actuatorid_6logs.csv`, designed in MuJoCo with ",
        "the day 2 values), so its real-arm number is measured.\n")
println("| Commands | designed in | day 1 sim | day 2 sim | leader sim | real arm |")
println("|---|---|---|---|---|---|")
rows = [("path itself (plain)", "nothing", path, real_error("plain")),
        ("ILC in MuJoCo", "day 2, MuJoCo", mujoco_ilc .+ mid', real_error("actuatorid_6logs")),
        (@sprintf("ILC (%.1f s)", seconds_ilc), "day 2", ilc_day2, "not run"),
        (@sprintf("compensate (%.1f s)", seconds_comp), "day 2", comp_day2, "not run"),
        ("ILC", "day 1", ilc_day1, "not run"),
        ("compensate", "day 1", comp_day1, "not run")]
for (name, where_, commands, real) in rows
    @printf("| %s | %s | %.1f | %.1f | %.1f | %s |\n", name, where_, track(day1, t, commands, path), track(day2, t, commands, path),
            track(leader, t, commands, path), real)
end
