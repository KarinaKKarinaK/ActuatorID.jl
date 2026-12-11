# Calibrate the actuators of the official SO-101 MuJoCo model on logs of a real arm.
#
#   julia --project -t auto hardware/calibrate_so101.jl
#
# Fits position and velocity gain, armature, damping, friction loss, force range and
# delay of every joint, with the links of the official model, on two logs of the whole
# arm moving (the smallest and the largest move). The position gain shows in how far a
# joint sags under gravity, so it is found on the loaded joints; the search starts
# from 17.8 N m/rad per 16 units of the servo's P setting, the value in the model's
# own joints_properties.xml. Writes
# hardware/results/so101_calibrated.toml and the MuJoCo XML lines to paste into the
# model. hardware/replay_mujoco.py then checks the result on logs kept out of the fit.

using ActuatorID
using Printf

names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
pose = [2047, 1400, 2500, 2047, 2047, 2047]                 # counts the arm was held at
zero = [2048, 2048, 2048, 2048, 2048, 1426]                 # count at the model's zero angle
offset = (pose .- zero) .* (2pi / 4096)
arm, _ = load_arm(joinpath(@__DIR__, "..", "validation", "data", "arm", "arm.toml"))

function absolute(name)
    log = load_log_matrix(joinpath(@__DIR__, "logs", "so101_arm_$name.csv"), names)
    return (; t = log.t, commands = log.commands .+ offset', angles = log.angles .+ offset')
end
logs = absolute.(["small", "big"])

# start from what the single-joint fits found: a lag of 57 ms, 42 rad/s² and 4.6 rad/s
p_setting = [16, 32, 32, 16, 16, 16]                        # read from the servos, hardware/results/so101_registers.md
inertia = [mass_matrix(arm, offset)[i, i] + 0.028 for i in 1:6]
start = map(inertia, p_setting) do total, p
    kp = 17.8 * p / 16
    limit = 42 * total
    damping = limit / 4.6
    JointServo(; kp, kv = max(0.057 * kp - damping, 0.1), damping, friction = 0.05, limit, delay = 0.008, armature = 0.028)
end
solver = Symbol(get(ARGS, 1, "semi_implicit"))         # or stick_slip, the step MuJoCo takes
out = get(ARGS, 2, "so101_calibrated")
seconds = @elapsed result = fit_arm(arm, logs; start, hold = true, solver, tie_armature = true,
    iterations = 100)
@printf("fit of %d logs: %.0f s, %s\n\n", length(logs), seconds, result.converged ? "converged" : "not converged")

println("| Joint | kp | kv | damping | frictionloss | forcerange | delay, ms | armature | Error left, mrad |")
println("|---|---|---|---|---|---|---|---|---|")
for (name, s, e, rmse) in zip(names, result.servos, result.stderr, result.rmse)
    @printf("| %s | %.1f ± %.1f | %.2f ± %.2f | %.3f ± %.3f | %.3f ± %.3f | %.2f ± %.2f | %.1f ± %.1f | %.4f | %.1f |\n", name, s.kp, e.kp, s.kv, e.kv,
        s.damping, e.damping, s.friction, e.friction, s.limit, e.limit, 1000 * s.delay, 1000 * e.delay, s.armature, 1000 * rmse)
end
save_servos(joinpath(@__DIR__, "results", "$out.toml"), names, result.servos)
write(joinpath(@__DIR__, "results", "$out.xml"), mujoco_xml(names, result.servos))
