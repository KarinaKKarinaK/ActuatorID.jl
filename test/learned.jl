@testset "learned friction" begin
    base = ServoParams(; k = 180.0, kv = 8.0, b = 6.0, c = 3.0, limit = 60.0, delay = 0.03)
    # friction that is highest just as the joint starts to move (the Stribeck effect),
    # which a viscous and a Coulomb term together cannot describe
    stribeck(speed) = 4.0 * exp(-(speed / 0.4)^2) * tanh(speed / 0.05)
    true_friction(speed) = base.b * speed + base.c * tanh(speed / 0.05) + stribeck(speed)
    noise = 0.001

    @testset "the network is odd in speed and starts at zero" begin
        weights = randn(StableRNG(31), ActuatorID.weight_count(5))
        net = FrictionNet(weights, 5, 2.0)
        @test net(0.0) == 0.0
        @test net(-0.7) ≈ -net(0.7)
        @test net(0.7) != 0.0
        fresh = FrictionNet(ActuatorID.initial_weights(5, StableRNG(32)), 5, 2.0)
        @test all(fresh(speed) == 0.0 for speed in -3:0.5:3)
    end

    t, command = test_signal()
    angle = simulate(base, t, command; extra_friction = stribeck) .+ noise .* randn(StableRNG(33), length(t))
    physical = fit(t, command, angle)
    learned = fit_friction(t, command, angle; physical)

    @testset "it explains what the physical model cannot" begin
        @test physical.rmse > 2.5 * noise
        @test isapprox(learned.rmse, noise; rtol = 0.1)
        @test learned.physical_rmse == physical.rmse
    end

    @testset "the learned curve is the true friction" begin
        for speed in 0.05:0.05:2.5
            @test isapprox(friction(learned, speed), true_friction(speed); rtol = 0.06)
            @test friction(learned, -speed) ≈ -friction(learned, speed)
        end
        # the physical model alone is far off where the extra friction acts
        physical_only(speed) = physical.params.b * speed + physical.params.c * tanh(speed / 0.05)
        @test abs(physical_only(0.8) - true_friction(0.8)) > 0.2 * true_friction(0.8)
    end

    @testset "it also predicts a log it has not seen" begin
        other_t, other_command = test_signal(; amplitude = 0.3, duration = 6.0)
        other = simulate(base, other_t, other_command; extra_friction = stribeck) .+
                noise .* randn(StableRNG(34), length(other_t))
        rmse(model) = sqrt(sum(abs2, model .- other) / length(other))
        with_net = rmse(simulate(learned, other_t, other_command; angle0 = other[1]))
        without = rmse(simulate(physical.params, other_t, other_command; angle0 = other[1]))
        @test with_net < 1.3 * noise
        @test without > 2 * with_net
    end

    @testset "a joint with ordinary friction gets a network close to zero" begin
        short_t, short_command = test_signal(; duration = 5.0)
        plain = simulate(base, short_t, short_command) .+ noise .* randn(StableRNG(35), length(short_t))
        plain_fit = fit(short_t, short_command, plain)
        result = fit_friction(short_t, short_command, plain; physical = plain_fit, iterations = 150)
        # the network and the physical terms can trade a little between them,
        # but the network stays small next to the real friction (3 to 18 here)
        @test maximum(abs(result.net(speed)) for speed in 0.05:0.05:2.5) < 1.0
        @test result.rmse > 0.9 * noise
        for speed in (0.2, 1.0, 2.0)
            @test isapprox(friction(result, speed), base.b * speed + base.c * tanh(speed / 0.05); rtol = 0.1)
        end
    end
end
