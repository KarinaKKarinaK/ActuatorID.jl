# Runs once when the package is precompiled, so the first whole-arm fit in a new Julia session
# (and from Python, `actuatorid.fit_arm` and `actuatorid-calibrate`) does not compile it again.
# The calls and keyword arguments match the Python package's, a six-joint arm as the SO-101, a
# short log and one iteration: the compiled code depends on the types, not on how long the fit
# runs. The one-joint `fit` is left out: it added about 28 s to the install to save 2 s per run.
@setup_workload let # local names: `names = ...` at top level would assign Base.names before Julia 1.12
    box(name, parent) = Link(name, parent, SVector(0.0, 0.0, 0.05), SMatrix{3,3,Float64,9}(I), SVector(0.0, 1.0, 0.0),
        0.1, SVector(0.02, 0.0, 0.0), SMatrix{3,3,Float64,9}(I) * 1e-5)
    arm = Arm([box("joint$j", j - 1) for j in 1:6], SVector(0.0, 0.0, -9.81))
    names = ["joint$j" for j in 1:6]
    servos = [JointServo(; kp = 17.8, kv = 1.0, damping = 0.3, friction = 0.05, limit = 1.5, delay = 0.008, armature = 0.028) for _ in 1:6]
    t = collect(0:0.005:1.0)
    commands = [0.3 * sin(2pi * (0.5 + j / 4) * s) for s in t, j in 1:6]
    @compile_workload begin
        angles = simulate_arm(arm, servos, t, commands; angles0 = commands[1, :], hold = true, solver = :semi_implicit, acceleration = nothing)
        logs = [(; t, commands, angles)]
        options = (; start = servos, hold = true, solver = :semi_implicit, tie_armature = true, free = Tuple(DEFAULT_FREE),
            iterations = 1, window = 10.0, errors = true)
        chosen, result, tried = fit_acceleration(arm, logs; options...)
        mujoco_xml(names, result.servos)
        fit_arm(arm, logs; acceleration = fill(40.0, 6), options..., tolerance = 1e-6, errors = false)
        simulate_arm(arm, result.servos, t, commands; angles0 = angles[1, :], hold = true, solver = :semi_implicit, acceleration = fill(40.0, 6))
    end
end
