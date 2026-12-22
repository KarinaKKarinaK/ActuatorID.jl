using LinearAlgebra

# two arms with different shapes and motors: the SO-101 and the Koch low-cost arm
@testset "rigid body dynamics against MuJoCo: $name" for (name, first_joint) in (("arm", "shoulder_pan"), ("koch", "base_rotation"))
    folder = joinpath(@__DIR__, "..", "validation", "data", name)
    arm, joints = load_arm(joinpath(folder, "arm.toml"))
    n = length(arm)
    @test n == 6 && joints[1]["name"] == first_joint

    # random states with MuJoCo's own mass matrix and bias forces
    rows = [parse.(Float64, split(line, ',')) for line in readlines(joinpath(folder, "dynamics.csv"))[2:end]]
    @test length(rows) == 40
    for row in rows
        q, qd = row[1:n], row[n+1:2n]
        expected_mass = reshape(row[2n+1:2n+n^2], n, n)'
        expected_bias = row[2n+n^2+1:end]
        mass = mass_matrix(arm, q)
        @test maximum(abs.(mass .- expected_mass)) < 1e-9
        @test maximum(abs.(bias_forces(arm, q, qd) .- expected_bias)) < 1e-8
        @test mass ≈ mass'
        @test isposdef(Symmetric(mass))
    end

    @testset "torque is mass times acceleration plus bias" begin
        q, qd, qdd = collect(0.1:0.1:0.6), collect(-0.3:0.2:0.7), collect(1.0:-0.4:-1.0)
        @test inverse_dynamics(arm, q, qd, qdd) ≈ mass_matrix(arm, q) * qdd .+ bias_forces(arm, q, qd)
    end

    @testset "gravity does no net work around a closed path" begin
        # at rest the bias is the gradient of the potential energy, so its curl is zero:
        # the derivative of torque i with angle j equals that of torque j with angle i
        q = collect(0.2:0.15:0.95)
        jacobian = ActuatorID.ForwardDiff.jacobian(x -> bias_forces(arm, x, zero(x)), q)
        @test maximum(abs.(jacobian .- jacobian')) < 1e-10
    end
end

# nine more arms from MuJoCo Menagerie, from 1 kg hobby arms to 30 kg industrial ones
@testset "rigid body dynamics on more arms: $name" for name in sort(readdir(joinpath(@__DIR__, "..", "validation", "data", "zoo")))
    folder = joinpath(@__DIR__, "..", "validation", "data", "zoo", name)
    arm, _ = load_arm(joinpath(folder, "arm.toml"))
    n = length(arm)
    rows = [parse.(Float64, split(line, ',')) for line in readlines(joinpath(folder, "dynamics.csv"))[2:end]]
    for row in rows
        q, qd = row[1:n], row[n+1:2n]
        expected_mass = reshape(row[2n+1:2n+n^2], n, n)'
        expected_bias = row[2n+n^2+1:end]
        @test norm(mass_matrix(arm, q) .- expected_mass) < 1e-8 * norm(expected_mass)
        @test norm(bias_forces(arm, q, qd) .- expected_bias) < 1e-7 * max(norm(expected_bias), 1e-3)
    end
end

# The mass matrix runs on every step of every fit window, one window per thread. A triple
# product such as `m * r * r'` takes a generic path in LinearAlgebra that dispatches at
# run time; under ForwardDiff duals and many threads that path crashed Julia 1.11 (signal 11).
@testset "mass matrix does not allocate" begin
    arm, _ = load_arm(joinpath(@__DIR__, "..", "validation", "data", "arm", "arm.toml"))
    n = length(arm)
    for T in (Float64, ActuatorID.ForwardDiff.Dual{Nothing,Float64,14})
        b = ActuatorID.pose!(ActuatorID.Buffers{T}(n), arm, T.(collect(range(-1, 1, n))))
        ActuatorID.mass_matrix!(b, arm)
        @test (@allocated ActuatorID.mass_matrix!(b, arm)) == 0
    end
end
