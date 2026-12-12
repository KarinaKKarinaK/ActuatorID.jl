# Which test move would pin down the values a whole-arm fit leaves loose?
#
#   julia --project -t 4 hardware/design_arm.jl     # hardware/results/so101_design.md
#
# For a candidate command signal, the fitted model gives the exact sensitivity of every
# simulated joint angle to every value (ForwardDiff through the simulator), and from it the
# standard error each value would have if the arm were fitted on that move with the noise
# left in today's fits. Values are fitted as logs, so the standard errors are relative.
# The candidates all last 20 s: the two logs today's fit uses, and moves designed for the
# shoulder pan, whose gain the fit pins down worst (56 ± 27 N m/rad).

using ActuatorID
using ForwardDiff
using LinearAlgebra
using Printf

root = joinpath(@__DIR__, "..")
names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
offset = ([2047, 1400, 2500, 2047, 2047, 2047] .- [2048, 2048, 2048, 2048, 2048, 1426]) .* (2pi / 4096)
arm, _ = load_arm(joinpath(root, "validation", "data", "arm", "arm.toml"))
_, servos = load_servos(joinpath(root, "hardware", "results", "so101_calibrated.toml"))
fields = (:kp, :kv, :damping, :friction, :limit, :delay)
noise = 0.008  # rad, the error today's fits leave

function logged(name)
    log = load_log_matrix(joinpath(root, "hardware", "logs", "so101_arm_$name.csv"), names)
    keep = log.t .<= 20.0
    return log.t[keep], log.commands[keep, :] .+ offset'
end

# relative standard errors of every value, from a fit to this move alone
function errors(t, commands)
    q0 = [log(getfield(s, f)) for s in servos for f in fields]
    function angles(q)
        fitted = [JointServo(; (f => exp(q[(j-1)*length(fields)+k]) for (k, f) in enumerate(fields))...,
                             armature = servos[j].armature) for j in 1:6]
        return vec(simulate_arm(arm, fitted, t, commands; hold = true, solver = :semi_implicit))
    end
    J = ForwardDiff.jacobian(angles, q0, ForwardDiff.JacobianConfig(angles, q0, ForwardDiff.Chunk(12)))
    covariance = noise^2 * pinv(J' * J)
    return reshape(sqrt.(max.(diag(covariance), 0)), length(fields), 6)
end

t = collect(0:0.01:20.0)
others(t) = repeat(offset', length(t))  # every other joint held at the pose
function pan(signal)
    c = others(t)
    c[:, 1] .+= signal.(t)
    return c
end
steps(size, every) = τ -> size * (isodd(floor(Int, τ / every)) ? 1 : -1)
chirp(amplitude) = τ -> amplitude * sin(2pi * (0.3 * τ + (4.0 - 0.3) / (2 * 20.0) * τ^2))

candidates = [
    "arm_small, logged (in today's fit)" => logged("small"),
    "arm_big, logged (in today's fit)" => logged("big"),
    "pan only: steps of ±0.05 rad every 0.5 s" => (t, pan(steps(0.05, 0.5))),
    "pan only: steps of ±0.2 rad every 0.8 s" => (t, pan(steps(0.2, 0.8))),
    "pan only: sweep 0.3 to 4 Hz, ±0.05 rad" => (t, pan(chirp(0.05))),
    "pan only: sweep 0.3 to 4 Hz, ±0.15 rad" => (t, pan(chirp(0.15))),
]
println("Predicted standard error of the shoulder pan's values after fitting the arm on one 20 s move,")
println("in % of the value (`hardware/design_arm.jl`; noise $(1000 * noise) mrad, the values of so101_calibrated.toml).\n")
println("| Move | ", join(string.(fields), " | "), " |")
println("|---|", "---|"^length(fields))
for (label, (tt, c)) in candidates
    e = errors(tt, c)
    println("| ", label, " | ", join((@sprintf("%.0f", 100 * x) for x in e[:, 1]), " | "), " |")
end

# the best move for the pan, as a command file for the next session on the arm:
#   python3 hardware/log_feetech_arm.py --pose 3:2500,2:1400,1:2047,4:2047,5:2047,6:2047 \
#       --names shoulder_pan,shoulder_lift,elbow_flex,wrist_flex,wrist_roll,gripper --move --amplitude 0.2 \
#       --rate 100 --duration 20 --signal file:hardware/design/pan_sweep.csv --full --acceleration 254 --out hardware/logs_design/so101_mid_pansweep.csv
mkpath(joinpath(root, "hardware", "design"))
open(joinpath(root, "hardware", "design", "pan_sweep.csv"), "w") do io
    println(io, "t,", join(("command_$n" for n in names), ","))
    sweep = chirp(0.15)
    for τ in t
        println(io, @sprintf("%.3f,%.6f,0,0,0,0,0", τ, sweep(τ)))
    end
end
