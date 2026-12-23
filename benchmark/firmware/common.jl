# Shared by fit.jl, locked.jl and registers.jl: the locked split of the firmware-model study, log reading,
# starts and scores. All paths are relative to the repository. Results: benchmark/results/firmware.md.
using ActuatorID, Printf, Random, Statistics

const ROOT = normpath(joinpath(@__DIR__, "..", ".."))
const HW = joinpath(ROOT, "hardware")
const NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
const ARM, _ = load_arm(joinpath(ROOT, "python", "actuatorid", "so101.toml"))
const START = load_servos(joinpath(ROOT, "python", "actuatorid", "so101_start.toml"))[2]
const FITS = get(ENV, "FIRMWARE_FITS", joinpath(@__DIR__, "fits"))

# t from zero, commands and angles in rad, and the supply voltage per joint when the log has it
function read_log(path; offset = zeros(1, 6))
    lines = filter(!isempty, strip.(readlines(path)))
    header = strip.(split(lines[1], ','))
    rows = [parse.(Float64, split(l, ',')) for l in lines[2:end]]
    col(n) = (i = findfirst(==(n), header); i === nothing ? nothing : [r[i] for r in rows])
    t = col("t")
    volts = col("voltage_" * NAMES[1]) === nothing ? nothing : reduce(hcat, [col("voltage_" * n) for n in NAMES])
    return (; t = t .- t[1], commands = reduce(hcat, [col("command_" * n) for n in NAMES]) .+ offset,
        angles = reduce(hcat, [col("angle_" * n) for n in NAMES]) .+ offset, volts)
end

# the older follower's logs are relative to the pose of the move
const ZERO = [2048, 2048, 2048, 2048, 2048, 1426]
const POSES = Dict("mid" => [2047, 1400, 2500, 2047, 2047, 2047], "high" => [2047, 1700, 2200, 2047, 2047, 2047],
    "side" => [2500, 1400, 2500, 2300, 2047, 2047])
pose_offset(pose) = ((POSES[pose] .- ZERO) .* (2pi / 4096))'
read_old(rel) = read_log(joinpath(HW, rel); offset = pose_offset(occursin("teleop", rel) ? "mid" : split(basename(rel), "_")[2]))

# The split was written before any modelling; the test logs are read only by locked.jl.
function split_of(arm; parts = (:train, :val))
    if arm in ("follower_day2", "follower_day1", "leader")
        prefix = Dict("follower_day2" => "follower_day2_", "follower_day1" => "follower_", "leader" => "leader_small_moves_")[arm]
        train = arm == "leader" ? ["mid_steps", "mid_random1", "mid_small", "high_random1", "high_small", "side_steps", "side_small"] :
                ["mid_steps", "mid_random1", "high_random1", "side_steps"]
        lists = (; train, val = ["side_random1"], test = ["high_steps", "mid_random2"])
        f(name) = (; name, session = arm, log = read_log(joinpath(HW, "logs_record", prefix * name * ".csv")))
        return NamedTuple{parts}(Tuple(f.(lists[p]) for p in parts))
    end
    arm == "old" || throw(ArgumentError("arm must be follower_day2, follower_day1, leader or old"))
    g(rel) = (; name = basename(rel), session = occursin("teleop", rel) ? "old_teleop" : "old_arm2", log = read_old(rel))
    train = ["logs_arm/so101_mid_small.csv", "logs_arm/so101_mid_big.csv", "logs_teleop/so101_teleop1.csv",
        "logs_arm/so101_high_big.csv", "logs_arm/so101_side_big.csv", "logs_arm/so101_mid_random1.csv"]
    val = ["logs_arm2/so101_$(p)_random4.csv" for p in ("high", "mid", "side")]
    test = vcat(["logs_arm2/" * f for f in sort(readdir(joinpath(HW, "logs_arm2"))) if !occursin("random4", f)],
        ["logs_teleop/so101_teleop$k.csv" for k in 2:6])
    lists = (; train, val, test)
    return NamedTuple{parts}(Tuple(g.(lists[p]) for p in parts))
end

# start 1 is the shipped start; starts 2 to 5 multiply every positive value by exp(0.5 z), seeds 2 to 5.
# `extra` draws per joint keep the firmware starts of the study, which also drew for three controller scales.
function perturb(values, seed; extra = 0)
    seed == 1 && return values
    rng = MersenneTwister(seed)
    map(values) do s
        T = typeof(s)
        out = T(map(f -> (v = getfield(s, f); v > 0 && isfinite(v) ? v * exp(0.5 * randn(rng)) : v), fieldnames(T))...)
        foreach(_ -> randn(rng), 1:extra)
        out
    end
end
firmware_start(seed) = perturb(FirmwareServo.(START), seed; extra = 3)

sim_default(servos, limit, log) = simulate_arm(ARM, servos, log.t, log.commands; angles0 = log.angles[1, :], hold = true,
    solver = :semi_implicit, acceleration = limit)
sim_firmware(servos, registers, log) = simulate_firmware(ARM, servos, log.t, log.commands; registers, angles0 = log.angles[1, :], volts = log.volts)

# +-150 ms around sign changes of the measured speed (|v| < 0.02 rad/s counted as zero)
function reversal_mask(log)
    t, a = log.t, log.angles
    m = falses(size(a))
    for j in axes(a, 2)
        v = [(a[min(k + 3, end), j] - a[max(k - 3, 1), j]) / (t[min(k + 3, end)] - t[max(k - 3, 1)]) for k in eachindex(t)]
        s = sign.(ifelse.(abs.(v) .< 0.02, 0.0, v))
        last = 0.0
        for k in eachindex(s)
            s[k] == 0 && continue
            if last != 0 && s[k] != last
                m[searchsortedfirst(t, t[k] - 0.15):searchsortedlast(t, t[k] + 0.15), j] .= true
            end
            last = s[k]
        end
    end
    return m
end

errors_of(sim, log) = sim === nothing ? fill(1.0, size(log.angles)) : (sim .- log.angles) .^ 2
rms(sq) = 1000 * sqrt(sum(sq) / length(sq))   # mrad

function load_fits(arm)
    s = ActuatorID.TOML.parsefile(joinpath(FITS, "$(arm)_summary.toml"))
    _, default = load_servos(joinpath(FITS, "$(arm)_default.toml"))
    _, firmware, registers = load_firmware(joinpath(FITS, "$(arm)_firmware.toml"))
    return (; default, limit = s["default"]["acceleration"], firmware, registers, summary = s)
end
