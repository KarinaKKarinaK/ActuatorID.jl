# Do the error bars cover the truth when the model is right?
#
#   julia --project -t auto validation/error_bars.jl
#
# Thirty joints with different true values are simulated with the package's own model,
# the angle rounded to the 4096 counts of the real encoder, and fitted. For every
# fitted value the script counts how often the truth lies within two and within three
# standard errors, with the robust error bars and with the textbook ones.
# This checks the error bars against rounding only. A model that is itself slightly
# wrong, as any model of a real joint is, shifts the values by more than the bars show.

using ActuatorID
using Printf
using Random

step = 2pi / 4096
fields = (:k, :kv, :b, :c, :limit, :delay)
counts = Dict(kind => [0, 0, 0] for kind in (:robust, :textbook))     # within 2, within 3, total
for seed in 1:30
    rng = Xoshiro(seed)
    truth = ServoParams(; k = 100 + 200 * rand(rng), kv = 4 + 8 * rand(rng), b = 2 + 8 * rand(rng), c = 1 + 4 * rand(rng),
        limit = 40 + 40 * rand(rng), delay = 0.01 + 0.03 * rand(rng))
    t, command = test_signal(; rate = 200.0)
    angle = round.(simulate(truth, t, command; hold = true) ./ step) .* step
    result = fit(t, command, angle; hold = true)
    textbook = ActuatorID.standard_errors(result.params, result.free, t, command, angle; hold = true, robust = false)
    for (kind, errors) in ((:robust, result.stderr), (:textbook, textbook)), field in fields
        error = getfield(errors, field)
        isfinite(error) || continue
        z = abs(getfield(result.params, field) - getfield(truth, field)) / error
        counts[kind] .+= [z < 2, z < 3, 1]
    end
end
println("| Error bars | Truth within 2 standard errors | within 3 | Values |")
println("|---|---|---|---|")
for kind in (:robust, :textbook)
    two, three, total = counts[kind]
    @printf("| %s | %.0f%% | %.0f%% | %d |\n", kind, 100 * two / total, 100 * three / total, total)
end
println("\nFor independent errors 95% and 99.7% are expected.")
