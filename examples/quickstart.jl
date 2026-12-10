# Make a noisy log of a joint with known parameters, fit it, and write a report.
#
#   julia --project examples/quickstart.jl

using ActuatorID
using Random

truth = ServoParams(; k = 180.0, kv = 8.0, b = 6.0, c = 3.0, limit = 60.0, delay = 0.03)
log = synthetic_log(truth; noise = 0.002, rng = Random.Xoshiro(1))

result = fit(log.t, log.command, log.angle)
show(stdout, MIME"text/plain"(), result)

println("true values: k $(truth.k), kv $(truth.kv), b $(truth.b), c $(truth.c), limit $(truth.limit), delay $(truth.delay)")
println("report: ", report(joinpath(@__DIR__, "quickstart.html"), log, result; title = "Quickstart joint"))
