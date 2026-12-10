# Fit all joints of the arm together from the MuJoCo log and compare with the true values.
#
#   julia --project validation/validate_arm.jl

using ActuatorID
using Printf

folder = isempty(ARGS) ? joinpath(@__DIR__, "data", "arm") : ARGS[1]
arm, joints = load_arm(joinpath(folder, "arm.toml"))
names = [joint["name"] for joint in joints]
log = load_log_matrix(joinpath(folder, "log.csv"), names)

seconds = @elapsed start = first_guess(arm, log.t, log.commands, log.angles)
@printf("first guess from single-joint fits: %.0f s\n", seconds)
# every joint of the SO-101 has the same motor, so one rotor inertia is fitted for all
seconds = @elapsed result = fit_arm(arm, log.t, log.commands, log.angles; start, tie_armature = true)
@printf("whole-arm fit: %.0f s, %s\n", seconds, result.converged ? "converged" : "not converged")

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
