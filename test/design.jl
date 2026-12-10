@testset "designing the test move" begin
    joint = ServoParams(; k = 180.0, kv = 8.0, b = 6.0, c = 3.0, limit = 60.0, delay = 0.03)
    t, standard = test_signal()

    @testset "information grows with a livelier move" begin
        quiet = information(joint, t, 0.1 .* standard)
        full = information(joint, t, standard)
        @test isfinite(full)
        @test full > quiet
        # a move too small to reach the torque limit says nothing about the limit
        @test information(joint, t, 0.01 .* standard; free = (:limit,)) < full - 10
    end

    designed = design_signal(joint; trials = 150, rng = StableRNG(51))

    @testset "the designed move respects its limits" begin
        @test designed.t == t
        @test designed.command[1] == 0.0
        @test maximum(abs, designed.command) <= 0.5 + 1e-12
        @test design_signal(joint; trials = 150, rng = StableRNG(51)).command == designed.command
    end

    @testset "it is more informative than the standard move, and the fit shows it" begin
        @test designed.information > information(joint, t, standard) + 3
        errors(command) = begin
            angle = simulate(joint, t, command) .+ 0.002 .* randn(StableRNG(52), length(t))
            result = fit(t, command, angle)
            [getfield(result.stderr, name) / getfield(result.params, name) for name in result.free]
        end
        before, after = errors(standard), errors(designed.command)
        # the criterion shrinks the joint uncertainty of all values together: single
        # values may get slightly worse, but their product and the worst one improve
        @test prod(after) < prod(before) / 3
        @test maximum(after) < 0.7 * maximum(before)
    end
end
