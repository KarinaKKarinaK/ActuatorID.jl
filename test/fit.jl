using StableRNGs

relative_error(found, truth) = abs(found - truth) / truth

@testset "fit" begin
    truth = ServoParams(; k = 180.0, b = 14.0, c = 3.0, delay = 0.03)

    @testset "gradient matches finite differences" begin
        log = synthetic_log(truth; noise = 0.0, duration = 4.0)
        # finite differences only settle once the solver is run much tighter than the fit needs
        loss(x) = ActuatorID.mean_square_error(
            ActuatorID.to_params(x, 0.2), log.t, log.command, log.angle; tol = 1e-11)
        x = ActuatorID.from_params(ServoParams(; k = 120.0, b = 10.0, c = 2.0, delay = 0.02), 0.2)
        exact = ActuatorID.ForwardDiff.gradient(loss, x)
        step = 1e-3
        for i in eachindex(x)
            up, down = copy(x), copy(x)
            up[i] += step
            down[i] -= step
            @test isapprox(exact[i], (loss(up) - loss(down)) / 2step; rtol = 1e-3)
        end
    end

    @testset "parameter transform round trip" begin
        back = ActuatorID.to_params(ActuatorID.from_params(truth, 0.2), 0.2)
        @test back.k ≈ truth.k && back.b ≈ truth.b && back.c ≈ truth.c && back.delay ≈ truth.delay
    end

    @testset "recovers known parameters without noise" begin
        log = synthetic_log(truth; noise = 0.0)
        result = fit(log.t, log.command, log.angle)
        @test result.converged
        @test result.rmse < 1e-5
        for name in (:k, :b, :c, :delay)
            @test relative_error(getfield(result.params, name), getfield(truth, name)) < 1e-3
        end
    end

    @testset "recovers known parameters with sensor noise" begin
        noise = 0.002
        for (seed, joint) in enumerate((
            truth,
            ServoParams(; k = 40.0, b = 9.0, c = 1.0, delay = 0.05),
            ServoParams(; k = 900.0, b = 40.0, c = 6.0, delay = 0.01),
        ))
            log = synthetic_log(joint; noise, rng = StableRNG(seed))
            result = fit(log.t, log.command, log.angle)
            @test result.converged
            # the leftover error should be the noise that was added, nothing more
            @test isapprox(result.rmse, noise; rtol = 0.1)
            for name in (:k, :b, :c, :delay)
                found, expected = getfield(result.params, name), getfield(joint, name)
                @test relative_error(found, expected) < 0.05
                # and the reported uncertainty should cover the true value
                @test abs(found - expected) < 4 * getfield(result.stderr, name)
            end
        end
    end

    @testset "a joint with no Coulomb friction and no delay" begin
        clean = ServoParams(; k = 180.0, b = 14.0)
        log = synthetic_log(clean; noise = 0.002, rng = StableRNG(7))
        result = fit(log.t, log.command, log.angle)
        @test relative_error(result.params.k, clean.k) < 0.02
        @test relative_error(result.params.b, clean.b) < 0.02
        @test result.params.c < 0.1
        @test result.params.delay < 0.002
    end

    @testset "same data gives the same answer" begin
        log = synthetic_log(truth; noise = 0.002, rng = StableRNG(3), duration = 4.0)
        first = fit(log.t, log.command, log.angle)
        second = fit(log.t, log.command, log.angle)
        @test first.params == second.params
        @test first.rmse == second.rmse
    end

    @testset "rejects bad input" begin
        t = collect(0:0.01:1)
        @test_throws ArgumentError fit(t, zeros(5), zeros(length(t)))
        @test_throws ArgumentError fit(t[1:5], zeros(5), zeros(5))
        @test_throws ArgumentError fit(reverse(t), zeros(length(t)), zeros(length(t)))
    end
end

@testset "test signal" begin
    t, command = test_signal(; duration = 6.0, rate = 50.0, amplitude = 0.4)
    @test length(t) == length(command) == 301
    @test t[2] - t[1] ≈ 0.02
    @test command[1] == 0.0
    @test maximum(abs, command) <= 0.4
end
