# Fit one joint from a CSV log and print the result.
#
#   julia --project bin/fit_log.jl log.csv [--gravity] [--report report.html]

using ActuatorID

function main(args)
    isempty(args) && return println("usage: julia --project bin/fit_log.jl log.csv [--gravity] [--report report.html]")
    log = load_log(args[1])
    result = fit(log.t, log.command, log.angle; gravity = "--gravity" in args)
    show(stdout, MIME"text/plain"(), result)
    i = findfirst(==("--report"), args)
    if i !== nothing && i < length(args)
        println("report written to ", report(args[i+1], log, result; title = basename(args[1])))
    end
end

main(ARGS)
