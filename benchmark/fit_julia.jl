# Time one simulation, one gradient and a fit from one starting point on the benchmark log.
# Each call is run once first so that compile time is not counted.
#
#   julia --project benchmark/fit_julia.jl benchmark/soft_joint.csv

using ActuatorID
using Printf

log = load_log(ARGS[1])
guess = ServoParams(; k = 150.0, kv = 8.6, b = 8.6, c = 0.5, limit = 30.0, delay = 0.01)
fastest(f; runs) = (f(); minimum(@elapsed(f()) for _ in 1:runs))

seconds = fastest(() -> simulate(guess, log.t, log.command; angle0 = log.angle[1], tol = 1e-7); runs = 20)
@printf("one simulation: %.2f ms\n", 1000 * seconds)

free = collect(ActuatorID.MOTOR)
x = [ActuatorID.encode(name, getfield(guess, name), 0.2) for name in free]
loss(x) = ActuatorID.mean_square_error(ActuatorID.with_free(guess, free, x, 0.2), log.t, log.command, log.angle)
seconds = fastest(() -> ActuatorID.ForwardDiff.gradient(loss, x); runs = 20)
@printf("one gradient: %.2f ms\n", 1000 * seconds)

result = fit(log.t, log.command, log.angle; starts = [guess])
seconds = @elapsed result = fit(log.t, log.command, log.angle; starts = [guess])
@printf("fit from one start: %.0f ms, rmse %.5f rad\n", 1000 * seconds, result.rmse)
for name in result.free
    @printf("  %-6s %.5g\n", name, getfield(result.params, name))
end
