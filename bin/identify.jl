# From a log to fitted values, reports and simulator files in one command.
#
# One joint:
#   julia --project bin/identify.jl wrist_roll.csv --out results [--gravity] [--inertia 0.0284]
#
# A whole arm (the log has command_<joint> and angle_<joint> columns):
#   julia --project bin/identify.jl log.csv --arm arm.toml --out results [--armature 0.028] [--replay model.xml]
#
# Written to the output folder: report.html and explore.html (one joint), or
# fitted.toml, mujoco.xml and urdf.xml (whole arm, or one joint with --inertia).
# --replay puts the fitted values into a MuJoCo model and replays the log
# (needs Python with mujoco and numpy). Commands are taken as held until the next
# sample, as servos keep them; pass --no-hold if yours change smoothly between samples.

using ActuatorID
using Printf

option(args, name) = (i = findfirst(==(name), args); i === nothing || i == length(args) ? nothing : args[i+1])

function one_joint(path, folder, args)
    log = load_log(path)
    result = fit(log.t, log.command, log.angle; gravity = "--gravity" in args, hold = !("--no-hold" in args),
        stiff = "--stiff" in args)   # --stiff for a servo with its own stiff controller
    show(stdout, MIME"text/plain"(), result)
    name = splitext(basename(path))[1]
    println("report:   ", report(joinpath(folder, "report.html"), log, result; title = name))
    println("explorer: ", explore(joinpath(folder, "explore.html"), log, result; title = name))
    inertia = option(args, "--inertia")
    if inertia !== nothing
        servos = [JointServo(result.params, parse(Float64, inertia))]
        write_models(folder, [name], servos)
    end
end

function whole_arm(path, folder, args)
    arm, joints = load_arm(option(args, "--arm"))
    names = [joint["name"] for joint in joints]
    log = load_log_matrix(path, names)
    known = option(args, "--armature")
    armature = known === nothing ? nothing : parse(Float64, known)
    hold = !("--no-hold" in args)   # servos keep a command until the next one arrives
    start = first_guess(arm, log.t, log.commands, log.angles; armature)
    result = armature === nothing ? fit_arm(arm, log.t, log.commands, log.angles; start, tie_armature = true, hold, solver = :semi_implicit) :
             fit_arm(arm, log.t, log.commands, log.angles; start, hold, solver = :semi_implicit, free = filter(∉((:armature, :kp_load)), collect(fieldnames(JointServo))))
    for (i, name) in enumerate(names)
        s = result.servos[i]
        @printf("%-16s kp %8.3f  kv %7.3f  damping %6.3f  friction %6.3f  limit %7.3f  armature %.4f  (%.2f mrad left)\n",
            name, s.kp, s.kv, s.damping, s.friction, s.limit, s.armature, 1000 * result.rmse[i])
    end
    write_models(folder, names, result.servos)
    model = option(args, "--replay")
    if model !== nothing
        cp(path, joinpath(folder, "log.csv"); force = true)
        run(`python3 $(joinpath(@__DIR__, "..", "validation", "mujoco_check.py")) $model $folder`)
    end
end

function write_models(folder, names, servos)
    println("values:   ", save_servos(joinpath(folder, "fitted.toml"), names, servos))
    write(joinpath(folder, "mujoco.xml"), mujoco_xml(names, servos))
    write(joinpath(folder, "urdf.xml"), urdf_xml(names, servos))
    println("models:   ", joinpath(folder, "mujoco.xml"), ", ", joinpath(folder, "urdf.xml"))
end

function main(args)
    if isempty(args) || startswith(args[1], "--")
        return println("usage: julia --project bin/identify.jl log.csv [--arm arm.toml] [--out folder] [--gravity] [--inertia J] [--armature J] [--replay model.xml]")
    end
    folder = something(option(args, "--out"), "results")
    mkpath(folder)
    option(args, "--arm") === nothing ? one_joint(args[1], folder, args) : whole_arm(args[1], folder, args)
end

main(ARGS)
