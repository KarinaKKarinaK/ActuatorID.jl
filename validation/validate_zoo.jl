# Fit every arm under validation/data/zoo and summarise how far the fitted values are
# from the true ones. The logs are not kept in the repository; make them first with
# validation/mujoco_arm.py (see validation/README.md).
#
#   julia --project -t auto validation/validate_zoo.jl [arm names...]
#   ZOO_SECONDS=4 julia --project validation/validate_zoo.jl panda ur5e      # a quicker pass

using ActuatorID
using Printf

root = joinpath(@__DIR__, "data", "zoo")
arms = isempty(ARGS) ? sort(readdir(root)) : ARGS
fields = (:kp, :kv, :damping, :friction, :limit, :armature)

println("| Arm | Joints | Dynamics check | ", join(("`$f`" for f in fields), " | "), " | Time constant | Error left | Fit time |")
println("|---|---|---|", "---|"^length(fields), "---|---|---|")
for name in arms
    folder = joinpath(root, name)
    arm, joints = load_arm(joinpath(folder, "arm.toml"))
    n = length(arm)
    # rigid body dynamics against MuJoCo's own numbers
    rows = [parse.(Float64, split(line, ',')) for line in readlines(joinpath(folder, "dynamics.csv"))[2:end]]
    worst = maximum(rows) do row
        q, qd = row[1:n], row[n+1:2n]
        mass_error = maximum(abs.(mass_matrix(arm, q) .- reshape(row[2n+1:2n+n^2], n, n)'))
        max(mass_error, maximum(abs.(bias_forces(arm, q, qd) .- row[2n+n^2+1:end])))
    end
    logfile = joinpath(folder, "log.csv")
    if !isfile(logfile)
        @printf("| %s | %d | %.0e | no log.csv | | | | | | | |\n", name, n, worst)
        continue
    end
    log = load_log_matrix(logfile, [joint["name"] for joint in joints])
    # ZOO_SECONDS fits only the start of each log, for a quicker pass
    keep = findall(<=(parse(Float64, get(ENV, "ZOO_SECONDS", "10"))), log.t)
    log = (; t = log.t[keep], commands = log.commands[keep, :], angles = log.angles[keep, :])
    slow = joinpath(folder, "log_slow.csv")   # slow moves, where there are any: friction shows best there
    logs = isfile(slow) ? [log, load_log_matrix(slow, [joint["name"] for joint in joints])] : [log]
    seconds = @elapsed begin
        start = first_guess(arm, log.t, log.commands, log.angles)
        result = fit_arm(arm, logs; start, tie_armature = true, hold = true, solver = :semi_implicit)
    end
    # a stiff motor follows its command like a first order lag with this time constant;
    # it stays measurable when gain and damping on their own are not
    lag(kp, kv, damping) = (kv + damping) / kp
    lags = [abs(lag(s.kp, s.kv, s.damping) / lag(j["kp"], j["kv"], j["damping"]) - 1) for (s, j) in zip(result.servos, joints)
            if j["kv"] + j["damping"] > 0]
    lag_cell = isempty(lags) ? "n/a" : @sprintf("%.1f%%", 100 * maximum(lags))
    # largest difference from the true value over the joints, where the true value is
    # not zero and the log pins the fitted one down
    cells = map(fields) do field
        errors = Float64[]
        for (i, joint) in enumerate(joints)
            expected = joint[String(field)]
            (expected == 0 || !isfinite(getfield(result.stderr[i], field))) && continue
            push!(errors, abs(getfield(result.servos[i], field) - expected) / expected)
        end
        isempty(errors) ? "n/a" : @sprintf("%.1f%% (%d)", 100 * maximum(errors), length(errors))
    end
    @printf("| %s | %d | %.0e | %s | %s | %.1f to %.1f mrad | %.0f s |\n", name, n, worst, join(cells, " | "), lag_cell,
        1000 * minimum(result.rmse), 1000 * maximum(result.rmse), seconds)
    flush(stdout)
end
