@testset "compensate" begin
    folder = joinpath(@__DIR__, "..", "validation", "data", "arm")
    arm, _ = load_arm(joinpath(folder, "arm.toml"))
    _, servos = load_servos(joinpath(folder, "start.toml"))
    servos = [JointServo(s.kp, s.kv, s.damping, s.friction, s.limit, 0.02, s.armature) for s in servos]  # 20 ms of delay to make up for
    t = collect(0:0.01:2.0)
    path = repeat([0.0 -0.5 0.3 0.0 0.0 0.5], length(t))
    path[:, 2] .+= 0.2 .* sin.(2pi .* t)
    path[:, 3] .+= 0.2 .* (t .> 1.0)

    @testset "the ramp has a bounded derivative with respect to the commands" begin
        f(e) = vec(firmware_ramp(t, path .+ e[1] .* (t .< 1.5), path[1, :], 40.0))
        D = ActuatorID.ForwardDiff.jacobian(f, [0.0])
        @test all(isfinite, D) && maximum(abs, D) <= 1 + 1e-9
        @test firmware_ramp(t, path, path[1, :], 40.0) == ActuatorID.ForwardDiff.value.(firmware_ramp(t, path .+ ActuatorID.ForwardDiff.Dual(0.0, 1.0), path[1, :], 40.0))
    end

    @testset "compensated commands track better, within the bounds" begin
        r = compensate(arm, servos, t, path; acceleration = 40.0, iterations = 10, upper = 0.75)
        @test size(r.commands) == size(r.angles) == size(path)
        @test sqrt(sum(abs2, r.rmse)) < 0.5 * sqrt(sum(abs2, r.raw_rmse))
        @test r.angles ≈ simulate_arm(arm, servos, t, r.commands; angles0 = path[1, :], solver = :semi_implicit, acceleration = 40.0)
        @test all(r.commands .<= 0.75) && all(r.commands .>= minimum(path; dims = 1) .- 0.2)
        @test r.raw_angles ≈ simulate_arm(arm, servos, t, path; angles0 = path[1, :], solver = :semi_implicit, acceleration = 40.0)
    end

    @test_throws ArgumentError compensate(arm, servos, t[1:10], path)
end
