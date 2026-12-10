# Open the native explorer on a log: sliders for every parameter, live model curve.
#
#   julia --project=<an environment with GLMakie and ActuatorID> examples/explore_live.jl [log.csv] [--gravity]
#
# Without arguments it uses a simulated SO-101 joint from the validation data.

using GLMakie
using ActuatorID

path = isempty(ARGS) || startswith(ARGS[1], "--") ?
       joinpath(@__DIR__, "..", "validation", "data", "soft_500hz", "shoulder_lift.csv") : ARGS[1]
log = load_log(path)
result = fit(log.t, log.command, log.angle; gravity = isempty(ARGS) || "--gravity" in ARGS)
show(stdout, MIME"text/plain"(), result)

screen = display(explore_live(log, result; title = splitext(basename(path))[1]))
println("drag a slider; close the window to quit")
wait(screen)
