using StableRNGs

relative_error(found, truth) = abs(found - truth) / abs(truth)

# every fitted value should lie within `sigmas` standard errors of the truth
function covered(result, truth; sigmas = 4)
    return all(result.free) do name
        abs(getfield(result.params, name) - getfield(truth, name)) < sigmas * getfield(result.stderr, name)
    end
end

@testset "fit" begin
    # a soft, underdamped joint: every parameter leaves a clear mark on the response
    soft = ServoParams(; k = 180.0, kv = 8.0, b = 6.0, c = 3.0, limit = 60.0, delay = 0.03)
    # a stiff, overdamped joint, the kind whose two motor gains are hard to tell apart
    so101 = ServoParams(; k = 1286.0, kv = 114.0, b = 21.0, c = 1.8, limit = 105.0, delay = 0.01)
    noise = 0.002

    @testset "gradient matches finite differences" begin
        log = synthetic_log(soft; noise = 0.0, duration = 4.0)
        free = collect(ActuatorID.MOTOR)
        guess = ServoParams(; k = 120.0, kv = 5.0, b = 8.0, c = 2.0, limit = 45.0, delay = 0.02)
        # finite differences only settle once the solver is run much tighter than the fit needs
        loss(x) = ActuatorID.mean_square_error(
            ActuatorID.with_free(guess, free, x, 0.2), log.t, log.command, log.angle; tol = 1e-11)
        x = [ActuatorID.encode(name, getfield(guess, name), 0.2) for name in free]
        exact = ActuatorID.ForwardDiff.gradient(loss, x)
        step = 1e-3
        for i in eachindex(x)
            up, down = copy(x), copy(x)
            up[i] += step
            down[i] -= step
            @test isapprox(exact[i], (loss(up) - loss(down)) / 2step; rtol = 5e-3, atol = 1e-9)
        end
    end

    @testset "encode and decode are inverses" begin
        for (name, value) in ((:k, 180.0), (:limit, 60.0), (:delay, 0.03), (:gravity_sin, -12.0))
            @test ActuatorID.decode(name, ActuatorID.encode(name, value, 0.2), 0.2) ≈ value
        end
    end

    @testset "recovers known parameters without noise" begin
        for truth in (soft, so101)
            log = synthetic_log(truth; noise = 0.0)
            result = fit(log.t, log.command, log.angle)
            @test result.converged
            @test result.rmse < 1e-5
            for name in result.free
                @test relative_error(getfield(result.params, name), getfield(truth, name)) < 1e-3
            end
        end
    end

    @testset "recovers a soft joint from noisy data" begin
        log = synthetic_log(soft; noise, rng = StableRNG(1))
        result = fit(log.t, log.command, log.angle)
        @test result.converged
        # the leftover error should be the noise that was added, nothing more
        @test isapprox(result.rmse, noise; rtol = 0.1)
        @test covered(result, soft)
        for name in result.free
            @test relative_error(getfield(result.params, name), getfield(soft, name)) < 0.1
        end
    end

    @testset "reports honest uncertainty for a stiff joint" begin
        # at 100 Hz the two motor gains of a stiff joint are hard to tell apart,
        # so the fit may be off but its error bars must say so
        log = synthetic_log(so101; noise, rng = StableRNG(2))
        result = fit(log.t, log.command, log.angle)
        @test isapprox(result.rmse, noise; rtol = 0.1)
        @test covered(result, so101)
        @test relative_error(result.params.limit, so101.limit) < 0.15
        @test relative_error(result.params.b, so101.b) < 0.2
        # the gain is the uncertain one, the torque limit is not
        @test result.stderr.k / result.params.k > result.stderr.limit / result.params.limit
    end

    @testset "recovers a gravity load" begin
        loaded = ServoParams(; k = 180.0, kv = 8.0, b = 6.0, c = 3.0, limit = 60.0, delay = 0.03,
            gravity_sin = -20.0, gravity_cos = 9.0)
        log = synthetic_log(loaded; noise, rng = StableRNG(3))
        result = fit(log.t, log.command, log.angle; gravity = true)
        @test length(result.free) == 8
        @test isapprox(result.rmse, noise; rtol = 0.1)
        @test covered(result, loaded)
        @test relative_error(result.params.gravity_sin, loaded.gravity_sin) < 0.1
        @test relative_error(result.params.gravity_cos, loaded.gravity_cos) < 0.1
    end

    @testset "fits a chosen subset and keeps the rest fixed" begin
        truth = ServoParams(; k = 180.0, b = 14.0, delay = 0.02)
        log = synthetic_log(truth; noise, rng = StableRNG(4), duration = 4.0)
        result = fit(log.t, log.command, log.angle; free = (:k, :b, :delay))
        @test result.free == [:k, :b, :delay]
        @test relative_error(result.params.k, truth.k) < 0.02
        @test relative_error(result.params.b, truth.b) < 0.02
        @test result.params.limit == Inf && result.params.c == 0.0
        @test isnan(result.stderr.c) && isfinite(result.stderr.k)
    end

    @testset "says so when the log cannot pin a parameter down" begin
        # a tiny motion never reaches the torque limit, so the limit cannot be measured
        log = synthetic_log(soft; noise, rng = StableRNG(5), amplitude = 0.02, duration = 4.0)
        result = fit(log.t, log.command, log.angle)
        @test isinf(result.stderr.limit)
    end

    @testset "same data gives the same answer" begin
        log = synthetic_log(soft; noise, rng = StableRNG(6), duration = 4.0)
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
        @test_throws ArgumentError fit(t, zeros(length(t)), zeros(length(t)); free = (:k, :mass))
    end
end

@testset "test signal" begin
    t, command = test_signal(; duration = 6.0, rate = 50.0, amplitude = 0.4)
    @test length(t) == length(command) == 301
    @test t[2] - t[1] ≈ 0.02
    @test command[1] == 0.0
    @test maximum(abs, command) <= 0.4
end

@testset "fitting a log whose commands were held" begin
    truth = ServoParams(; k = 400.0, kv = 2.0, b = 14.0, c = 1.2, limit = 76.0, delay = 0.004)
    t, command = test_signal()
    angle = simulate(truth, t, command; hold = true) .+ 0.0005 .* randn(StableRNG(61), length(t))

    held = fit(t, command, angle; hold = true)
    @test isapprox(held.rmse, 0.0005; rtol = 0.15)
    @test isapprox(held.params.k, truth.k; rtol = 0.02)
    @test isapprox(held.params.limit, truth.limit; rtol = 0.02)
    @test isapprox(held.params.delay, truth.delay; atol = 0.001)

    # treating the commands as straight lines still fits, but has to explain the
    # holding as extra delay: about half a sample, here 5 ms
    straight = fit(t, command, angle)
    @test straight.params.delay > truth.delay + 0.003
    @test straight.rmse > held.rmse
end
