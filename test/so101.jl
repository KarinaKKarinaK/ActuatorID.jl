# A log from an independent physics engine: the official SO-101 model in MuJoCo with
# the motor gains of its joints_properties.xml, sampled at 500 Hz with the encoder
# resolution of the real servo. validation/mujoco_log.py wrote the log and the true values.
@testset "SO-101 wrist joint simulated in MuJoCo" begin
    folder = joinpath(@__DIR__, "..", "validation", "data", "soft_500hz")
    lines = readlines(joinpath(folder, "truth.csv"))
    names = Symbol.(split(lines[1], ',')[2:end])
    cells = split(only(filter(startswith("wrist_flex,"), lines)), ',')
    truth = Dict(zip(names, parse.(Float64, cells[2:end])))

    log = load_log(joinpath(folder, "wrist_flex.csv"))
    result = fit(log.t, log.command, log.angle; gravity = true)

    @test result.converged
    # the encoder step is 1.5 mrad, so this is about as close as any model can get
    @test result.rmse < 1e-3
    for name in (:k, :b, :limit, :gravity_cos)
        @test abs(getfield(result.params, name) - truth[name]) / truth[name] < 0.06
    end
    @test abs(result.params.c - truth[:c]) / truth[:c] < 0.1
    # this model has no velocity gain and no delay; the fit should find next to none
    @test result.params.kv < 0.05 * result.params.b
    @test result.params.delay < 0.002
    @test all(isfinite, (result.stderr.k, result.stderr.b, result.stderr.limit))
end
