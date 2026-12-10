@testset "model" begin
    t = collect(0:0.005:3)

    @testset "step response matches the closed form" begin
        # with only a gain and viscous friction this is a damped spring with a known answer
        k, b = 100.0, 6.0
        command = ones(length(t))
        angle = simulate(ServoParams(; k, b), t, command; angle0 = 0.0)
        decay = b / 2
        freq = sqrt(k - decay^2)
        exact = @. 1 - exp(-decay * t) * (cos(freq * t) + decay / freq * sin(freq * t))
        @test maximum(abs.(angle .- exact)) < 1e-6
    end

    @testset "motor and joint damping add up below the torque limit" begin
        command = ones(length(t))
        split = simulate(ServoParams(; k = 100.0, kv = 2.0, b = 4.0), t, command; angle0 = 0.0)
        joined = simulate(ServoParams(; k = 100.0, b = 6.0), t, command; angle0 = 0.0)
        @test maximum(abs.(split .- joined)) < 1e-7
    end

    @testset "torque limit caps the acceleration" begin
        # a large step saturates the motor, so the joint starts as a constant acceleration
        limit = 20.0
        command = fill(2.0, length(t))
        angle = simulate(ServoParams(; k = 500.0, limit), t, command; angle0 = 0.0)
        early = t .<= 0.2
        @test maximum(abs.(angle[early] .- limit .* t[early] .^ 2 ./ 2)) < 1e-6
    end

    @testset "delay shifts the response" begin
        command = [x < 0.5 ? 0.0 : 1.0 for x in t]
        base = simulate(ServoParams(; k = 100.0, b = 20.0), t, command)
        late = simulate(ServoParams(; k = 100.0, b = 20.0, delay = 0.1), t, command)
        shift = round(Int, 0.1 / 0.005)
        @test maximum(abs.(late[shift+1:end] .- base[1:end-shift])) < 1e-4
    end

    @testset "Coulomb friction slows the joint" begin
        command = ones(length(t))
        free = simulate(ServoParams(; k = 100.0, b = 6.0), t, command; angle0 = 0.0)
        rough = simulate(ServoParams(; k = 100.0, b = 6.0, c = 5.0), t, command; angle0 = 0.0)
        @test maximum(rough) < maximum(free)
    end

    @testset "gravity leaves a steady offset" begin
        p = ServoParams(; k = 200.0, b = 30.0, gravity_sin = -15.0, gravity_cos = 8.0)
        long = collect(0:0.01:10)
        angle = simulate(p, long, fill(0.4, length(long)))[end]
        # at rest the motor torque balances the gravity load
        @test abs(p.k * (0.4 - angle) + p.gravity_sin * sin(angle) + p.gravity_cos * cos(angle)) < 1e-4
        @test abs(angle - 0.4) > 0.005
    end

    @testset "starts at the commanded angle and stays there" begin
        command = fill(0.3, length(t))
        p = ServoParams(; k = 100.0, kv = 3.0, b = 6.0, c = 2.0, limit = 50.0, delay = 0.02)
        @test all(isapprox.(simulate(p, t, command), 0.3; atol = 1e-9))
    end

    @test_throws ArgumentError simulate(ServoParams(; k = 1.0), [0.0, 1.0], [0.0])
end
