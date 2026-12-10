@testset "deadband and backlash" begin
    t, command = test_signal()
    plain = ServoParams(; k = 400.0, b = 14.0, c = 1.2, limit = 76.0)

    @testset "deadband removes small errors only" begin
        @test ActuatorID.dead(0.003, 0.004) == 0.0
        @test ActuatorID.dead(-0.003, 0.004) == 0.0
        @test ActuatorID.dead(0.010, 0.004) ≈ 0.006
        @test ActuatorID.dead(-0.010, 0.004) ≈ -0.006
        @test ActuatorID.dead(0.010, 0.0) == 0.010
    end

    @testset "a deadband leaves the joint short of its target" begin
        target = fill(0.3, 801)
        time = collect(0:0.01:8)
        banded = ServoParams(; k = 400.0, b = 14.0, deadband = 0.004)
        final = simulate(banded, time, target; angle0 = 0.0)[end]
        # it stops somewhere inside the band, on either side, and not exactly on target
        @test 1e-4 < abs(0.3 - final) <= 0.004 + 1e-6
        exact = simulate(ServoParams(; k = 400.0, b = 14.0), time, target; angle0 = 0.0)[end]
        @test abs(exact - 0.3) < 1e-6
    end

    @testset "the output shaft only moves once the play is taken up" begin
        @test ActuatorID.engaged(0.0, 1.0, 0.02) < 1e-6        # in the middle of the play
        @test ActuatorID.engaged(0.014, 1.0, 0.02) > 0.99      # pushing against the forward end
        @test ActuatorID.engaged(0.014, -1.0, 0.02) < 1e-6     # backing away from it
        @test ActuatorID.engaged(-0.014, -1.0, 0.02) > 0.99    # pushing against the other end
    end

    @testset "backlash changes the response and no backlash leaves it alone" begin
        loose = ServoParams(; k = 400.0, b = 14.0, c = 1.2, limit = 76.0, backlash = 0.015)
        @test maximum(abs.(simulate(loose, t, command) .- simulate(plain, t, command))) > 0.005
        # zero backlash takes the two-state path and must give the earlier result exactly
        @test simulate(ServoParams(; k = 400.0, b = 14.0, c = 1.2, limit = 76.0, backlash = 0.0), t, command) ==
              simulate(plain, t, command)
    end

    @testset "both are recovered from a noisy log" begin
        truth = ServoParams(; k = 400.0, b = 14.0, c = 1.2, limit = 76.0, deadband = 0.004, backlash = 0.015)
        angle = simulate(truth, t, command) .+ 0.0005 .* randn(StableRNG(21), length(t))
        result = fit(t, command, angle; free = (:k, :b, :c, :limit, :deadband, :backlash))
        @test isapprox(result.rmse, 0.0005; rtol = 0.2)
        @test isapprox(result.params.deadband, truth.deadband; rtol = 0.1)
        @test isapprox(result.params.backlash, truth.backlash; rtol = 0.05)
        @test isapprox(result.params.k, truth.k; rtol = 0.02)
        # a model without them cannot explain the log
        without = fit(t, command, angle; free = (:k, :b, :c, :limit))
        @test without.rmse > 5 * result.rmse
    end
end
