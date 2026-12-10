# Fit all joints of the arm together from the MuJoCo log and compare with the true values.
#
#   julia --project validation/validate_arm.jl                               # the SO-101
#   julia --project validation/validate_arm.jl validation/data/koch armature=0.5   # the Koch arm
#
# `armature=...` gives the rotor inertia as known, for an arm where gravity is too weak
# to give the torque scale. The joint damping is then left out of the fit: where a motor
# never reaches its torque limit, it cannot be told apart from the velocity gain.

using ActuatorID
using Printf

folder = isempty(ARGS) ? joinpath(@__DIR__, "data", "arm") : ARGS[1]
arm, joints = load_arm(joinpath(folder, "arm.toml"))
names = [joint["name"] for joint in joints]
log = load_log_matrix(joinpath(folder, "log.csv"), names)
# a second log of slow moves, where there is one: friction shows best at low speed
slow = joinpath(folder, "log_slow.csv")
logs = isfile(slow) && !("fastonly" in ARGS) ? [log, load_log_matrix(slow, names)] : [log]

# fixed steps with implicit damping, as MuJoCo itself integrates; pass `adaptive` for the slower solver
solver = "adaptive" in ARGS ? :adaptive : :semi_implicit
known = findfirst(startswith("armature="), ARGS)
armature = known === nothing ? nothing : parse(Float64, split(ARGS[known], '=')[2])
seconds = @elapsed start = first_guess(arm, log.t, log.commands, log.angles; armature, hold = true)
@printf("first guess from single-joint fits: %.0f s\n", seconds)
save_servos(joinpath(folder, "start.toml"), names, start)   # the same start for benchmark/mujoco_sysid.py
if armature === nothing
    # the joints share one rotor inertia, which gives the joints without a gravity load their scale
    seconds = @elapsed result = fit_arm(arm, logs; start, tie_armature = true, hold = true, solver)
else
    start = [JointServo(s.kp, s.kv + s.damping, 0.0, s.friction, s.limit, s.delay, s.armature) for s in start]
    seconds = @elapsed result = fit_arm(arm, logs; start, hold = true, solver,
        free = (:kp, :kv, :friction, :limit, :delay))
end
@printf("whole-arm fit of %d log%s: %.0f s, %s\n", length(logs), length(logs) == 1 ? "" : "s", seconds, result.converged ? "converged" : "not converged")

for (i, joint) in enumerate(joints)
    @printf("\n%s: rmse %.2f mrad\n", joint["name"], 1000 * result.rmse[i])
    for name in result.free
        found, guess = getfield(result.servos[i], name), getfield(start[i], name)
        expected = get(joint, String(name), 0.0)
        off = expected == 0 ? "" : @sprintf("%+.1f%%", 100 * (found - expected) / expected)
        @printf("  %-9s fit %9.4f ± %-8.2g first guess %9.4f  true %9.4f  %s\n", name, found,
            getfield(result.stderr[i], name), guess, expected, off)
    end
end

fitted = joinpath(folder, "fitted.toml")
save_servos(fitted, names, result.servos)
println("\nfitted values written to ", fitted)
