@testset "several logs, robust errors and the fast arm integrator" begin
    p = ServoParams(; k = 180.0, kv = 8.0, b = 6.0, c = 3.0, limit = 60.0, delay = 0.03)
    fast = synthetic_log(p; rng = StableRNG(1))
    small = synthetic_log(p; rng = StableRNG(2), amplitude = 0.2)

    @testset "two logs fit like one and sharpen friction" begin
        one = fit(fast.t, fast.command, fast.angle)
        both = fit([fast, small])
        @test both.converged
        @test isapprox(both.params.k, p.k; rtol = 0.02)
        @test isapprox(both.params.c, p.c; rtol = 0.05)
        @test both.stderr.c < one.stderr.c
        @test_throws ArgumentError fit([])
    end

    @testset "a stiff servo gives its time constant" begin
        # gain far too high to see in a position log: only kv / k shows
        truth = ServoParams(; k = 1e5, kv = 5500.0, limit = 40.0, delay = 0.01, profile_acceleration = 42.0, profile_speed = 4.6)
        t, command = test_signal(; rate = 170.0)
        rng = StableRNG(7)
        angle = simulate(truth, t, command; hold = true) .+ 0.0005 .* randn(rng, length(t))
        result = fit([(; t, command, angle)]; stiff = true, hold = true)
        lag, lag_error = time_constant(result)
        @test isapprox(lag, 0.055; rtol = 0.05)
        @test 0 < lag_error < 0.01
        @test isapprox(result.params.profile_acceleration, 42.0; rtol = 0.05)
        @test result.rmse < 0.001
    end

    @testset "correlated residuals widen the error bars" begin
        rng = StableRNG(3)
        jacobian = randn(rng, 400, 2)
        white = 0.01 .* randn(rng, 400)
        # the same noise, repeated over ten samples in a row
        sticky = repeat(0.01 .* randn(rng, 40); inner = 10)
        q = [1.0, 2.0]
        @test ActuatorID.correlation_length(white) <= 1
        @test ActuatorID.correlation_length(sticky) >= 5
        plain = ActuatorID.errors_from(jacobian, q, white; robust = false)
        @test all(isapprox.(ActuatorID.errors_from(jacobian, q, white), plain; rtol = 0.3))
        smooth = cumsum(randn(rng, 400, 2); dims = 1) ./ 10      # a sensitivity that changes slowly, as real ones do
        @test all(ActuatorID.errors_from(smooth, q, sticky) .> 1.5 .* ActuatorID.errors_from(smooth, q, sticky; robust = false))
    end

    @testset "semi-implicit steps agree with the adaptive solver" begin
        arm, joints = load_arm(joinpath(@__DIR__, "..", "validation", "data", "arm", "arm.toml"))
        n = length(arm)
        servos = [JointServo(; kp = 17.8, damping = 0.6, friction = 0.052, limit = 3.35, armature = 0.028) for _ in 1:n]
        t = collect(0:0.002:1.0)
        commands = [0.2 * sin(2pi * 0.8 * time + i) for time in t, i in 1:n]
        exact = simulate_arm(arm, servos, t, commands; tol = 1e-9)
        coarse = simulate_arm(arm, servos, t, commands; solver = :semi_implicit, step = 0.001)
        miss(model, exact) = sqrt(sum(abs2, model .- exact) / length(exact))
        @test miss(coarse, exact) < 2e-3
        # first order: ten times smaller step, about ten times closer; without friction, which
        # the two solvers smooth differently around zero speed
        smooth = [JointServo(; kp = 17.8, damping = 0.6, limit = 3.35, armature = 0.028) for _ in 1:n]
        frictionless = simulate_arm(arm, smooth, t, commands; tol = 1e-9)
        stepped(step) = simulate_arm(arm, smooth, t, commands; solver = :semi_implicit, step)
        @test miss(stepped(0.0001), frictionless) < miss(stepped(0.001), frictionless) / 5
        @test_throws ArgumentError simulate_arm(arm, servos, t, commands; solver = :euler)

        # stiff motors: stable where an explicit fixed step of the same size would blow up
        stiff = [JointServo(; kp = 2000.0, kv = 400.0, damping = 50.0, limit = 80.0, armature = 0.01) for _ in 1:n]
        model = simulate_arm(arm, stiff, t, commands; solver = :semi_implicit)
        @test model !== nothing && maximum(abs, model) < 5

        # two logs of the whole arm give the same answer as the truth that made them
        logs = [(; t, commands, angles = exact), (; t, commands = 0.5 .* commands, angles = simulate_arm(arm, servos, t, 0.5 .* commands; tol = 1e-9))]
        result = fit_arm(arm, logs; start = servos, free = (:kp, :damping), solver = :semi_implicit, step = 0.0005, iterations = 10)
        @test all(isapprox(s.kp, 17.8; rtol = 0.05) for s in result.servos)

        # a log cut into windows: pieces cover every sample once, start at the measured
        # speed, and the fit gives the same answer as on the whole log
        pieces = ActuatorID.windows(logs[1], 0.4)
        @test length(pieces) == 3 && pieces[1].velocities0 === nothing
        @test sum(length(piece.t) for piece in pieces) == length(t) + 2      # neighbours share their edge sample
        @test isapprox(pieces[2].velocities0[1], 0.2 * 2pi * 0.8 * cos(2pi * 0.8 * pieces[2].t[1] + 1); atol = 0.15)
        cut = fit_arm(arm, logs; start = servos, free = (:kp, :damping), solver = :semi_implicit, step = 0.0005, iterations = 10, window = 0.4)
        @test all(isapprox(s.kp, 17.8; rtol = 0.08) for s in cut.servos)
    end
end

@testset "the search survives a curvature that overflows" begin
    x, _, _ = ActuatorID.levenberg_marquardt(x -> [1e200 * (x[1] - 1), x[2] - 2], [0.0, 0.0])
    @test all(isfinite, x)
end

@testset "a payload adds weight where it is held" begin
    arm, _ = load_arm(joinpath(@__DIR__, "..", "validation", "data", "arm", "arm.toml"))
    loaded = with_payload(arm, 0.25; link = 5, at = [0.0, 0.0, -0.08])
    @test loaded.links[5].mass ≈ arm.links[5].mass + 0.25
    @test arm.links[5].mass == 0.087                               # the arm given is left as it was
    still = zeros(6)
    empty, held = bias_forces(arm, zeros(6), still), bias_forces(loaded, zeros(6), still)
    @test abs(held[2]) > abs(empty[2]) && abs(held[3]) > abs(empty[3])   # shoulder and elbow carry more
    @test held[6] ≈ empty[6]                                       # the joint beyond the payload does not
    # a mass of zero changes nothing, and the inertia stays symmetric
    @test bias_forces(with_payload(arm, 0.0; link = 5), [0.3, -0.5, 0.8, 0.2, 0.1, 0.0], still) ≈ bias_forces(arm, [0.3, -0.5, 0.8, 0.2, 0.1, 0.0], still)
    @test loaded.links[5].inertia ≈ loaded.links[5].inertia'
    # a log's own arm is used for that log
    t = collect(0:0.005:0.6)
    commands = [0.1 * sin(2pi * time + i) for time in t, i in 1:6]
    servos = [JointServo(; kp = 17.8, damping = 0.6, limit = 3.35, armature = 0.028) for _ in 1:6]
    angles = simulate_arm(loaded, servos, t, commands; solver = :semi_implicit)
    right = fit_arm(arm, [(; t, commands, angles, arm = loaded)]; start = servos, free = (:kp,), solver = :semi_implicit, iterations = 5)
    wrong = fit_arm(arm, [(; t, commands, angles)]; start = servos, free = (:kp,), solver = :semi_implicit, iterations = 5)
    @test maximum(right.rmse) < 1e-6 < maximum(wrong.rmse)

    # a payload nobody weighed: the mass that explains the logs best is the one that was held
    empty = (; t, commands, angles = simulate_arm(arm, servos, t, commands; solver = :semi_implicit))
    found = fit_payload(arm, [empty], [(; t, commands, angles)], [0.15, 0.25, 0.35]; link = 5, at = [0.0, 0.0, -0.08],
        start = servos, free = (:kp,), solver = :semi_implicit, iterations = 5)
    @test isapprox(found.mass, 0.25; atol = 0.02)
    @test argmin(found.errors) == 2 && length(found.errors) == 3
end
