# Fit the default model and the firmware model on one arm's train logs: `starts` starts each, best on
# train kept, scored on train and validation only. Writes fits/<arm>_{default,firmware,summary}.toml.
#   julia --project -t 5 benchmark/firmware/fit.jl follower_day2 [starts = 5]
# The default model: start 1 chooses the acceleration limit (fit_acceleration), starts 2 to 5 fit at it.
include(joinpath(@__DIR__, "common.jl"))
arm = ARGS[1]
starts = length(ARGS) > 1 ? parse(Int, ARGS[2]) : 5
sp = split_of(arm)
train = [x.log for x in sp.train]
plain = [(; l.t, l.commands, l.angles) for l in train]
val(f) = rms(reduce(vcat, [vec(errors_of(f(x.log), x.log)) for x in sp.val]))
total(r) = 1000 * sqrt(sum(abs2, r.rmse) / length(r.rmse))
options = (; hold = true, solver = :semi_implicit, tie_armature = true, iterations = 40, window = 10.0, tolerance = 1e-4, errors = false)

runs, limit = [], nothing
for k in 1:starts
    secs = @elapsed if k == 1
        global limit, r, _ = fit_acceleration(ARM, plain; start = START, options...)
    else
        global r = fit_arm(ARM, plain; start = perturb(START, k), acceleration = limit, options...)
    end
    push!(runs, (r.servos, total(r), secs)); @printf("default start %d: train %.2f mrad (%.0f s)\n", k, runs[end][2], secs); flush(stdout)
end
b = argmin([r[2] for r in runs])
default = (; servos = runs[b][1], train = runs[b][2], val = val(l -> sim_default(runs[b][1], limit, l)), best = b, secs = sum(r[3] for r in runs))

registers = FirmwareRegisters()
fruns = []
for k in 1:starts
    secs = @elapsed r = fit_firmware(ARM, train; start = firmware_start(k), registers)
    push!(fruns, (r.servos, total(r), secs)); @printf("firmware start %d: train %.2f mrad (%.0f s), converged %s\n", k, fruns[end][2], secs, r.converged); flush(stdout)
end
b = argmin([r[2] for r in fruns])
firmware = (; servos = fruns[b][1], train = fruns[b][2], val = val(l -> sim_firmware(fruns[b][1], registers, l)), best = b, secs = sum(r[3] for r in fruns))

mkpath(FITS)
save_servos(joinpath(FITS, "$(arm)_default.toml"), NAMES, default.servos)
save_firmware(joinpath(FITS, "$(arm)_firmware.toml"), NAMES, firmware.servos, registers)
number(x) = x === nothing ? "inf" : x isa Number ? @sprintf("%.10g", x) : "[" * join((@sprintf("%.10g", v) for v in x), ", ") * "]"
open(joinpath(FITS, "$(arm)_summary.toml"), "w") do io
    for (tag, m) in (("default", default), ("firmware", firmware))
        println(io, "[$tag]\ntrain_mrad = $(number(m.train))\nval_mrad = $(number(m.val))\nbest_start = $(m.best)\nstarts = $starts\nfit_seconds = $(round(Int, m.secs))")
        tag == "default" && println(io, "acceleration = $(number(limit))")
        println(io)
    end
end
for (tag, m) in (("default", default), ("firmware", firmware))
    @printf("%s %s: train %.2f, val %.2f mrad, best start %d, %d-start fit %.0f s\n", arm, tag, m.train, m.val, m.best, starts, m.secs)
end
