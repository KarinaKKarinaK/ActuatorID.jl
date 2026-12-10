# Fit the MuJoCo logs in a folder and compare with the true parameters.
#
#   julia --project validation/validate.jl validation/data/soft_500hz

using ActuatorID
using Printf

folder = isempty(ARGS) ? joinpath(@__DIR__, "data", "soft_500hz") : ARGS[1]
lines = readlines(joinpath(folder, "truth.csv"))
names = Symbol.(split(lines[1], ',')[2:end])

for line in lines[2:end]
    cells = split(line, ',')
    joint = cells[1]
    truth = Dict(zip(names, parse.(Float64, cells[2:end])))
    log = load_log(joinpath(folder, joint * ".csv"))
    # the MuJoCo script keeps every command until the next sample, so `hold` matches it
    seconds = @elapsed result = fit(log.t, log.command, log.angle; gravity = true, hold = true)
    @printf("\n%s: rmse %.5f rad, %s, %.1f s\n", joint, result.rmse,
        result.converged ? "converged" : "not converged", seconds)
    for name in result.free
        found = getfield(result.params, name)
        expected = get(truth, name, 0.0)
        off = expected == 0 || abs(expected) < 1 ? "" : @sprintf("%+.1f%%", 100 * (found - expected) / expected)
        @printf("  %-12s fit %10.4f ± %-9.3g true %10.4f  %s\n", name, found, getfield(result.stderr, name), expected, off)
    end
end
