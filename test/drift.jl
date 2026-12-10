@testset "drift between two fits" begin
    healthy = ServoParams(; k = 180.0, kv = 8.0, b = 6.0, c = 3.0, limit = 60.0, delay = 0.03)
    worn = ServoParams(; k = 180.0, kv = 8.0, b = 6.0, c = 7.5, limit = 60.0, delay = 0.03)
    fits = map(((healthy, 11), (healthy, 12), (worn, 13))) do (joint, seed)
        log = synthetic_log(joint; noise = 0.002, rng = StableRNG(seed))
        fit(log.t, log.command, log.angle)
    end

    # two logs of the same healthy joint differ only by noise
    @test isempty(drift(fits[1], fits[2]))

    # more Coulomb friction is reported, and nothing else is
    changed = drift(fits[1], fits[3])
    @test first.(changed) == [:c]
    before, after = last(only(changed))
    @test isapprox(before, 3.0; rtol = 0.1) && isapprox(after, 7.5; rtol = 0.1)
end
