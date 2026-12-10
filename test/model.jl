@testset "model" begin
    t = collect(0:0.005:3)

    @testset "step response matches the closed form" begin
        # with no Coulomb friction and no delay this is a damped spring with a known answer
        k, b = 100.0, 6.0
        u = ones(length(t))
        angle = simulate(ServoParams(; k, b), t, u; angle0 = 0.0)
        decay = b / 2
        freq = sqrt(k - decay^2)
        exact = @. 1 - exp(-decay * t) * (cos(freq * t) + decay / freq * sin(freq * t))
        @test maximum(abs.(angle .- exact)) < 1e-6
    end

    @testset "delay shifts the response" begin
        u = [x < 0.5 ? 0.0 : 1.0 for x in t]
        base = simulate(ServoParams(; k = 100.0, b = 20.0), t, u)
        late = simulate(ServoParams(; k = 100.0, b = 20.0, delay = 0.1), t, u)
        shift = round(Int, 0.1 / 0.005)
        @test maximum(abs.(late[shift+1:end] .- base[1:end-shift])) < 1e-4
    end

    @testset "Coulomb friction slows the joint" begin
        u = ones(length(t))
        free = simulate(ServoParams(; k = 100.0, b = 6.0), t, u; angle0 = 0.0)
        rough = simulate(ServoParams(; k = 100.0, b = 6.0, c = 5.0), t, u; angle0 = 0.0)
        @test maximum(rough) < maximum(free)
    end

    @testset "starts at the commanded angle and stays there" begin
        u = fill(0.3, length(t))
        angle = simulate(ServoParams(; k = 100.0, b = 6.0, c = 2.0, delay = 0.02), t, u)
        @test all(isapprox.(angle, 0.3; atol = 1e-9))
    end

    @test_throws ArgumentError simulate(ServoParams(; k = 1.0, b = 1.0), [0.0, 1.0], [0.0])
end
