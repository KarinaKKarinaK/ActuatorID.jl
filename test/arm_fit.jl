@testset "whole arm" begin
    folder = joinpath(@__DIR__, "..", "validation", "data", "arm")
    arm, joints = load_arm(joinpath(folder, "arm.toml"))
    names = [joint["name"] for joint in joints]
    log = load_log_matrix(joinpath(folder, "log.csv"), names)
    n = length(arm)
    # MuJoCo's own values; a command held between samples acts like half a sample of delay
    truth = [JointServo(; kp = j["kp"], kv = j["kv"], damping = j["damping"], friction = j["friction"],
        limit = j["limit"], armature = j["armature"], delay = 0.001) for j in joints]
    rmse(model, angles) = [sqrt(sum(abs2, model[:, i] .- angles[:, i]) / size(angles, 1)) for i in 1:size(angles, 2)]

    @testset "log has the expected shape" begin
        @test size(log.commands) == size(log.angles) == (length(log.t), n)
        @test log.t[2] - log.t[1] ≈ 0.002
    end

    @testset "with the true values the simulation follows MuJoCo" begin
        model = simulate_arm(arm, truth, log.t, log.commands; angles0 = log.angles[1, :])
        # all six joints moving at once for ten seconds, within two encoder steps on average
        @test all(rmse(model, log.angles) .< 2 * 2pi / 4096)
    end

    @testset "wrong values are visibly worse" begin
        wrong = [JointServo(s.kp, s.kv, s.damping, s.friction, s.limit, s.delay, 2 * s.armature) for s in truth]
        good = simulate_arm(arm, truth, log.t, log.commands; angles0 = log.angles[1, :])
        bad = simulate_arm(arm, wrong, log.t, log.commands; angles0 = log.angles[1, :])
        @test sum(rmse(bad, log.angles)) > 3 * sum(rmse(good, log.angles))
    end

    @testset "gravity loads the lifting joints and not the base" begin
        pose = zeros(n)
        torques = [gravity_amplitude(arm, i, pose) for i in 1:n]
        @test torques[1] < 1e-6                 # shoulder_pan turns about a vertical axis
        @test torques[2] > 0.3 && torques[3] > 0.1
        @test torques[2] > torques[4] > torques[6]
    end

    @testset "a short fit moves wrong values toward the true ones" begin
        window = 1:1000                         # the first two seconds
        t, commands, angles = log.t[window], log.commands[window, :], log.angles[window, :]
        start = [JointServo(1.3 * s.kp, s.kv, s.damping, s.friction, 0.8 * s.limit, s.delay, s.armature) for s in truth]
        result = fit_arm(arm, t, commands, angles; start, free = (:kp, :limit), iterations = 25)
        before = simulate_arm(arm, start, t, commands; angles0 = angles[1, :])
        @test sum(result.rmse) < 0.5 * sum(rmse(before, angles))
        closer(field) = count(abs(getfield(result.servos[i], field) - getfield(truth[i], field)) <
                              abs(getfield(start[i], field) - getfield(truth[i], field)) for i in 1:n)
        @test closer(:kp) >= 5
        # values that were not fitted stay as given, and get no error bar
        @test all(result.servos[i].armature == start[i].armature for i in 1:n)
        @test all(isnan(result.stderr[i].armature) for i in 1:n)
        @test result.free == [:kp, :limit]
    end

    @testset "a value at its bound does not take the other error bars with it" begin
        # one value pinned at its bound, two that only show as their sum
        jacobian = randn(StableRNG(5), 200, 4)
        jacobian[:, 4] .= jacobian[:, 3]
        q, residual = [1.0, 2.0, 0.5, 0.5], 0.01 .* randn(StableRNG(6), 200)
        bars = ActuatorID.errors_from(jacobian, q, residual; robust = false, pinned = [false, true, false, false])
        @test isfinite(bars[1]) && all(isinf, bars[2:4])
        # the pinned and unidentifiable values are held fixed: the same as fitting the first alone
        @test bars[1] ≈ ActuatorID.errors_from(jacobian[:, 1:1], q[1:1], residual; robust = false)[1] rtol = 0.02
        # a sensitivity that is not finite (NaN) costs that value its error bar, not every value
        broken = copy(jacobian)
        broken[7, 2] = NaN
        bars = ActuatorID.errors_from(broken, q, residual; robust = false, pinned = [false, false, false, false])
        @test isfinite(bars[1]) && isinf(bars[2])

        # the same on a whole arm: delays at zero, and a torque limit never reached, so only kv + damping shows
        window = 1:1000
        t, commands = log.t[window], log.commands[window, :]
        start = [JointServo(s.kp, 0.3, s.damping, s.friction, 1e3, 0.0, s.armature) for s in truth]
        angles = simulate_arm(arm, start, t, commands; angles0 = log.angles[1, :], solver = :semi_implicit)
        angles .+= 1e-4 .* randn(StableRNG(7), size(angles)...)
        result = fit_arm(arm, t, commands, angles; start, free = (:kp, :kv, :damping, :delay), solver = :semi_implicit, iterations = 0)
        @test all(isfinite(result.stderr[i].kp) for i in 1:n)
        @test all(isinf(result.stderr[i].delay) && isinf(result.stderr[i].kv) && isinf(result.stderr[i].damping) for i in 1:n)
    end

    @testset "a known rotor inertia sets the scale of the first guess" begin
        window = 1:1500
        guess = first_guess(arm, log.t[window], log.commands[window, :], log.angles[window, :]; armature = 0.028)
        @test all(s.armature == 0.028 for s in guess)
        # the position gain of the lifting joints comes out near the true 17.8 N m/rad
        @test all(isapprox(guess[i].kp, 17.8; rtol = 0.15) for i in 2:4)
    end

    @testset "bad input is rejected" begin
        @test_throws ArgumentError simulate_arm(arm, truth[1:3], log.t, log.commands)
        @test_throws ArgumentError simulate_arm(arm, truth, log.t, log.commands[:, 1:3])
        @test_throws ArgumentError fit_arm(arm, log.t, log.commands, log.angles; start = truth, free = (:kp, :mass))
    end
end

@testset "export" begin
    servos = [JointServo(; kp = 17.8, kv = 0.1, damping = 0.6, friction = 0.052, limit = 3.35, delay = 0.004, armature = 0.028),
        JointServo(; kp = 20.0)]
    names = ["shoulder_pan", "wrist_roll"]

    @testset "physical values from a single-joint fit" begin
        p = ServoParams(; k = 400.0, kv = 2.0, b = 14.0, c = 1.2, limit = 76.0, delay = 0.004)
        s = JointServo(p, 0.044; link_inertia = 0.016)
        @test s.kp ≈ 17.6 && s.kv ≈ 0.088 && s.damping ≈ 0.616 && s.friction ≈ 0.0528
        @test s.limit ≈ 3.344 && s.delay == 0.004 && s.armature ≈ 0.028
    end

    @testset "MuJoCo and URDF text" begin
        xml = mujoco_xml(names, servos)
        @test occursin("""<joint name="shoulder_pan" armature="0.028" damping="0.6" frictionloss="0.052"/>""", xml)
        @test occursin("""<position name="shoulder_pan" joint="shoulder_pan" kp="17.8" kv="0.1" forcerange="-3.35 3.35" delay="0.004" nsample="3"/>""", xml)
        @test occursin("""nsample="5"/>""", mujoco_xml(names, servos; timestep = 0.001))
        # the servo motor option: below full drive the same as kp * error, then capped at kp / drive_gain
        arm1, _ = load_arm(joinpath(@__DIR__, "..", "validation", "data", "arm", "arm.toml"))
        t1 = collect(0:0.01:0.5)
        c1 = repeat(zeros(6)', length(t1)); c1[t1 .>= 0.1, 2] .= 0.2
        s1 = fill(JointServo(; kp = 20.0, kv = 0.5, damping = 0.1, limit = 2.0, armature = 0.03), 6)
        a1 = simulate_arm(arm1, s1, t1, c1; solver = :semi_implicit, drive_gain = fill(2.0, 6))
        @test a1 !== nothing && all(isfinite, a1)
        @test_throws ArgumentError simulate_arm(arm1, s1, t1, c1; drive_gain = fill(2.0, 6))
        # the firmware ramp: a step becomes a move that never accelerates faster than allowed
        r1 = firmware_ramp(t1, c1, zeros(6), 39.0)
        @test r1[1, 2] == 0 && isapprox(r1[end, 2], 0.2; atol = 1e-6)
        @test maximum(abs, diff(diff(r1[:, 2])) ./ 0.01^2) <= 39.0 * 1.05
        @test simulate_arm(arm1, s1, t1, c1; solver = :semi_implicit, acceleration = 39.0) ≈
              simulate_arm(arm1, s1, t1, r1; solver = :semi_implicit)
        # the limit is found from the logs: data made with a ramp picks a ramp
        made = simulate_arm(arm1, s1, t1, c1; solver = :semi_implicit, acceleration = 20.0)
        chosen, _, tried, ends = fit_acceleration(arm1, [(; t = t1, commands = c1, angles = made)]; candidates = (nothing, 20.0),
                                                  start = s1, solver = :semi_implicit, iterations = 5, free = (:kp,))
        @test chosen == 20.0
        @test first(ends[1]) == chosen && issorted(last.(ends))  # the finished fits, best first
        # servos that do not agree: only the shoulder lift ramps, and only it is given a limit
        c2 = repeat(zeros(6)', length(t1)); c2[t1 .>= 0.1, 2:3] .= 0.2
        own = [Inf, 20.0, Inf, Inf, Inf, Inf]
        @test firmware_ramp(t1, c2, zeros(6), own)[:, 3] == c2[:, 3]
        @test firmware_ramp(t1, c2, zeros(6), own)[:, 2] == firmware_ramp(t1, c2, zeros(6), 20.0)[:, 2]
        made = simulate_arm(arm1, s1, t1, c2; solver = :semi_implicit, acceleration = own)
        chosen, fitted, tried = fit_acceleration(arm1, [(; t = t1, commands = c2, angles = made)]; candidates = (nothing, 20.0),
                                                 start = s1, solver = :semi_implicit, iterations = 5, free = (:kp,))
        @test chosen[2] == 20.0 && chosen[3] == Inf && length(tried) == 3
        @test last(tried[3]) < 0.1 * min(last(tried[1]), last(tried[2]))
        # a ramped goal moves between samples too: a coarse log must not add a lag of half a sample
        fine = collect(0:0.001:0.6); wave = repeat(0.2 .* (fine .>= 0.12), 1, 6); coarse = 1:12:length(fine)
        truth = simulate_arm(arm1, s1, fine, wave; hold = true, solver = :semi_implicit, acceleration = 39.0)[coarse, :]
        seen = simulate_arm(arm1, s1, fine[coarse], wave[coarse, :]; hold = true, solver = :semi_implicit, acceleration = 39.0)
        @test maximum(abs, seen .- truth) < 1e-3
        # the in-place solve of the fixed-step solvers against the general one
        a = mass_matrix(arm1, fill(0.3, 6)) + 0.01I
        @test ActuatorID.solve_spd!(copy(a), collect(1.0:6)) ≈ a \ collect(1.0:6)
        # a joint without a torque limit gets no force range
        @test occursin("""<position name="wrist_roll" joint="wrist_roll" kp="20" kv="0"/>""", xml)
        urdf = urdf_xml(names, servos)
        @test occursin("""<dynamics damping="0.6" friction="0.052"/>""", urdf)
        @test occursin("""<limit effort="3.35"/>""", urdf)
        @test count("<limit", urdf) == 1
    end

    @testset "values survive a round trip through a file" begin
        mktempdir() do folder
            back_names, back = load_servos(save_servos(joinpath(folder, "fitted.toml"), names, servos))
            @test back_names == names
            @test back[1] == servos[1]
            @test back[2].kp == 20.0 && back[2].limit == Inf
        end
    end
end

@testset "stick-slip solver" begin
    # one link swinging 0.5 kg at 0.2 m, as on BAM's pendulum test rig
    rig = Arm([Link("servo", 0, zero(ActuatorID.SVector{3}), ActuatorID.SMatrix{3,3}(1.0I), ActuatorID.SVector(0.0, 1, 0), 0.5,
                    ActuatorID.SVector(0.0, 0, -0.2), ActuatorID.SMatrix{3,3}(1e-8I))], ActuatorID.SVector(0.0, 0, -9.81))
    truth = [JointServo(; kp = 17.8, damping = 0.6, friction = 0.052, limit = 3.35, delay = 0.01, armature = 0.028)]
    t = collect(0:0.005:6)
    commands = reshape(0.6 .* sign.(sin.(1.3 .* t)) .+ 0.2 .* sin.(4 .* t), :, 1)
    angles = simulate_arm(rig, truth, t, commands; angles0 = [0.0], hold = true, solver = :stick_slip)

    @testset "static friction holds a joint the motor barely pushes" begin
        weak = [JointServo(; kp = 1.0, friction = 0.5, armature = 0.028)]
        flat = simulate_arm(rig, weak, t, fill(0.1, length(t), 1); angles0 = [0.0], hold = true, solver = :stick_slip)
        @test all(==(0.0), flat)
    end

    @testset "fitting its own log recovers the values" begin
        start = [JointServo(; kp = 12.0, damping = 0.4, friction = 0.03, limit = 2.5, delay = 0.02, armature = 0.02)]
        result = fit_arm(rig, t, commands, angles; start, hold = true, solver = :stick_slip,
                         free = (:kp, :damping, :friction, :limit, :delay, :armature))
        s = result.servos[1]
        for name in (:kp, :damping, :friction, :limit, :armature)
            @test getfield(s, name) ≈ getfield(truth[1], name) rtol = 0.01
        end
        @test s.delay ≈ 0.01 atol = 5e-4
    end
end

@testset "load-dependent gain" begin
    # the BAM-style pendulum: its gravity torque swings with the angle, and so does the gain
    rig = Arm([Link("servo", 0, zero(ActuatorID.SVector{3}), ActuatorID.SMatrix{3,3}(1.0I), ActuatorID.SVector(0.0, 1, 0), 0.5,
                    ActuatorID.SVector(0.0, 0, -0.2), ActuatorID.SMatrix{3,3}(1e-8I))], ActuatorID.SVector(0.0, 0, -9.81))
    truth = [JointServo(; kp = 17.8, damping = 0.6, friction = 0.052, limit = 3.35, delay = 0.01, armature = 0.028, kp_load = 0.4)]
    t = collect(0:0.005:6)
    commands = reshape(0.9 .* sign.(sin.(1.3 .* t)) .+ 0.2 .* sin.(4 .* t), :, 1)
    angles = simulate_arm(rig, truth, t, commands; angles0 = [0.0], hold = true, solver = :semi_implicit)
    one_gain = [JointServo(; kp = 17.8, damping = 0.6, friction = 0.052, limit = 3.35, delay = 0.01, armature = 0.028)]

    @testset "it is off unless asked for" begin
        @test JointServo(; kp = 1.0).kp_load == 0
        @test JointServo(1.0, 0, 0, 0, Inf, 0, 0).kp_load == 0
        @test !(:kp_load in fit_arm(rig, t, commands, angles; start = one_gain, hold = true, solver = :semi_implicit, iterations = 1).free)
        path = tempname() * ".toml"
        save_servos(path, ["servo"], truth)
        @test load_servos(path)[2] == truth
        @test occursin("kp_load 0.4", mujoco_xml(["servo"], truth))
    end

    @testset "fitting kp and kp_load recovers both" begin
        result = fit_arm(rig, t, commands, angles; start = one_gain, hold = true, solver = :semi_implicit, free = (:kp, :kp_load))
        @test result.servos[1].kp ≈ 17.8 rtol = 0.01
        @test result.servos[1].kp_load ≈ 0.4 rtol = 0.02
        @test maximum(result.rmse) < 1e-5
    end
end

@testset "prior: a flat direction ends at the same values whatever the path" begin
    # the torque limit is never reached, so only kv + damping shows in the angles: without the
    # prior each search keeps the split it started from, with it both end at the same split
    arm, _ = load_arm(joinpath(@__DIR__, "..", "validation", "data", "arm", "arm.toml"))
    t = collect(0:0.01:0.5)
    c = repeat(zeros(6)', length(t)); c[t .>= 0.1, 2] .= 0.05
    truth = fill(JointServo(; kp = 20.0, kv = 0.4, damping = 0.2, limit = 50.0, armature = 0.03), 6)
    made = simulate_arm(arm, truth, t, c; solver = :semi_implicit)
    starts = [fill(JointServo(; kp = 20.0, kv = kv, damping = 0.6 - kv, limit = 50.0, armature = 0.03), 6) for kv in (0.5, 0.15)]
    fits(prior) = [fit_arm(arm, t, c, made; start, prior, prior_at = truth, free = (:kv, :damping), solver = :semi_implicit,
                           iterations = 50, errors = false).servos[2] for start in starts]
    plain, pulled = fits(0.0), fits(1e-3)  # exact data: a strong pull costs nothing here
    @test abs(plain[1].kv - plain[2].kv) > 0.1                               # the logs alone do not decide it
    @test pulled[1].kv ≈ pulled[2].kv rtol = 1e-3
    @test pulled[1].kv + pulled[1].damping ≈ 0.6 rtol = 1e-3                 # the sum the logs show is kept
end
