# Firmware-emulating servo model (opt-in): the stock Feetech STS3215 position loop, run at its own
# 1 kHz tick in whole encoder counts, with the controller read from the servo registers and only the
# motor and friction fitted. Results: benchmark/results/firmware.md.

"""
    FirmwareRegisters(; P, D, I, bias, dead_cw, dead_ccw, torque_limit, acceleration, d_period = 10,
                      counts = 4096 / 2π, volts = 7.4)

Controller registers of the servos of an arm, one value per joint, for [`simulate_firmware`](@ref).
Called without arguments it gives the registers read on our SO-101 follower (Feetech STS3215,
firmware 2563; hardware/results/so101_registers.md); any keyword replaces that value.

- `P`, `D`, `I`: registers 21, 22, 23. The loop is `P * e / 4 + D * de / 8` in 0.1 % duty, with `e`
  the error in encoder counts and `de` its change over `d_period` ticks. `I` must be 0 (the integral
  term is not modelled).
- `bias`: register 24 (start force), added as `bias * sign(out)`.
- `dead_cw`, `dead_ccw`: registers 26 and 27, the dead zone in counts, subtracted from the error.
- `torque_limit`: register 48, the largest drive in 0.1 %.
- `acceleration`: the firmware's goal ramp, rad/s² (registers 41, 85, 86; 39 on the SO-101;
  `Inf` for none).
- `d_period`: ticks between updates of the D term's error change. Register 81 may set it; it is not
  known, and 10 was chosen on validation logs.
- `counts`: encoder counts per radian. `volts`: the supply voltage the fitted `tau` refers to.

The leader arm is assumed to use the same values as the follower; that was not read back.

# Examples

```jldoctest
julia> r = FirmwareRegisters();

julia> r.P, r.torque_limit[6]
([16, 32, 32, 16, 16, 16], 500)

julia> FirmwareRegisters(; P = [8, 16, 16, 8, 8, 8]).P[2]
16
```
"""
struct FirmwareRegisters
    P::Vector{Int}
    D::Vector{Int}
    I::Vector{Int}
    bias::Vector{Int}
    dead_cw::Vector{Int}
    dead_ccw::Vector{Int}
    torque_limit::Vector{Int}
    acceleration::Vector{Float64}
    d_period::Int
    counts::Float64
    volts::Float64
end

function FirmwareRegisters(; P = [16, 32, 32, 16, 16, 16], D = fill(32, 6), I = fill(0, 6), bias = fill(16, 6),
        dead_cw = fill(1, 6), dead_ccw = fill(1, 6), torque_limit = [1000, 1000, 1000, 1000, 1000, 500],
        acceleration = fill(39.0, 6), d_period = 10, counts = 4096 / 2pi, volts = 7.4)
    each(v) = v isa Number ? fill(v, length(P)) : collect(v)
    r = FirmwareRegisters(collect(Int, P), Int.(each(D)), Int.(each(I)), Int.(each(bias)), Int.(each(dead_cw)), Int.(each(dead_ccw)),
        Int.(each(torque_limit)), Float64.(each(acceleration)), Int(d_period), Float64(counts), Float64(volts))
    n = length(r.P)
    all(f -> length(getfield(r, f)) == n, (:D, :I, :bias, :dead_cw, :dead_ccw, :torque_limit, :acceleration)) ||
        throw(ArgumentError("every register needs one value per joint"))
    all(iszero, r.I) || throw(ArgumentError("the firmware model has no integral term: register I must be 0, got $(r.I)"))
    r.d_period >= 1 || throw(ArgumentError("d_period must be at least 1"))
    return r
end

const REGISTER_FIELDS = (:P, :D, :I, :bias, :dead_cw, :dead_ccw, :torque_limit, :acceleration)

"""
    FirmwareServo(; tau, kemf = 0, damping = 0, friction = 0, limit = Inf, delay = 0, armature = 0)
    FirmwareServo(s::JointServo; tau = 3.0)

Motor and friction values of one joint for [`simulate_firmware`](@ref), in physical units. The
torque is `clamp(tau * V/volts * duty - kemf * speed, ±limit) - damping * speed - friction * sign(speed)`,
with `duty` from the firmware loop (-1 to 1) and `V` the supply voltage.

- `tau`: torque at full drive and the nominal voltage, N m
- `kemf`: back-EMF, N m s/rad
- `damping`, `friction`, `limit`, `delay`, `armature`: as in [`JointServo`](@ref)

From a `JointServo` (a start for [`fit_firmware`](@ref)) `kv` becomes `kemf` and `kp` is dropped:
the registers give the controller.

# Examples

```jldoctest
julia> s = FirmwareServo(JointServo(; kp = 18.0, kv = 0.5, limit = 3.3, armature = 0.02));

julia> s.tau, s.kemf, s.limit
(3.0, 0.5, 3.3)
```
"""
struct FirmwareServo{T<:Real}
    tau::T
    kemf::T
    damping::T
    friction::T
    limit::T
    delay::T
    armature::T
end

FirmwareServo(values::Vararg{Real,7}) = FirmwareServo(promote(values...)...)
FirmwareServo(; tau, kemf = 0.0, damping = 0.0, friction = 0.0, limit = Inf, delay = 0.0, armature = 0.0) =
    FirmwareServo(tau, kemf, damping, friction, limit, delay, armature)
FirmwareServo(s::JointServo; tau = 3.0) = FirmwareServo(tau, s.kv, s.damping, s.friction, s.limit, s.delay, s.armature)
FirmwareServo(s::FirmwareServo; tau = s.tau) = FirmwareServo(tau, s.kemf, s.damping, s.friction, s.limit, s.delay, s.armature)

const FIRMWARE_FIELDS = fieldnames(FirmwareServo)

# Exact integer rounding forward, the identity's derivative backward (straight-through estimator):
# rounding has zero derivative almost everywhere, which would leave a fit nothing to follow.
st_round(x::Real) = round(x)
st_round(x::ForwardDiff.Dual{T}) where {T} = ForwardDiff.Dual{T}(st_round(ForwardDiff.value(x)), ForwardDiff.partials(x))

plain(x::ForwardDiff.Dual) = plain(ForwardDiff.value(x))
plain(x::Real) = x

"""
    simulate_firmware(arm, servos, t, commands; registers = FirmwareRegisters(), angles0 = commands[1, :],
                      velocities0 = nothing, volts = nothing, ramp = true, step = 0.001, duty = nothing)

Angles of all joints at the times `t` (one column per joint) with the servo firmware's own loop in
place of a PD controller: every `step` (the 1 kHz tick) the error in whole encoder counts goes through
the dead zone, `P * e / 4 + D * de / 8`, the start-force bias and the torque limit of `registers`
([`FirmwareRegisters`](@ref)); the drive turns the motor of every `FirmwareServo`, and the rigid body
dynamics of `arm` move the joints. Returns `nothing` if the simulation blows up.

`ramp = true` passes the commands through [`firmware_ramp`](@ref) at `registers.acceleration` first;
pass `false` if they are ramped already. `volts`, one row per sample and one column per joint,
is the measured supply voltage (the `voltage_<joint>` columns of a telemetry log); without it the
voltage is `registers.volts`. A matrix `duty` (samples by joints) is filled with the drive, -1 to 1.

Rounding is exact in the forward pass, so the result moves in steps when a value changes. ForwardDiff
derivatives go through it as if it were not there; that is what [`fit_firmware`](@ref) follows.
This model has no MuJoCo, URDF or Isaac Lab export: those simulators have no such controller.

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
names, start = load_servos(joinpath(folder, "start.toml"))
log = load_log_matrix(joinpath(folder, "log.csv"), names)
servos = FirmwareServo.(start)
angles = simulate_firmware(arm, servos, log.t[1:500], log.commands[1:500, :]; angles0 = log.angles[1, :])
size(angles)   # (500, 6), rad
```
"""
function simulate_firmware(arm::Arm, servos, t, commands; registers::FirmwareRegisters = FirmwareRegisters(), angles0 = commands[1, :],
        velocities0 = nothing, volts = nothing, ramp = true, step = 0.001, duty = nothing)
    n = length(arm)
    size(commands) == (length(t), n) || throw(ArgumentError("commands must have one row per sample and one column per joint"))
    length(servos) == n || throw(ArgumentError("need one FirmwareServo per joint"))
    length(registers.P) == n || throw(ArgumentError("registers are for $(length(registers.P)) joints, the arm has $n"))
    servos = [s isa FirmwareServo ? s : FirmwareServo(s) for s in servos]
    ramp && (commands = firmware_ramp(t, commands, angles0, registers.acceleration; step))
    T = promote_type(map(s -> typeof(s.tau), servos)..., eltype(commands), Float64)
    reg, counts, period = registers, registers.counts, registers.d_period
    q = T.(angles0)
    v = velocities0 === nothing ? zeros(T, n) : T.(velocities0)
    angles = Matrix{T}(undef, length(t), n)
    angles[1, :] .= q
    columns = [view(commands, :, i) for i in 1:n]
    drive, resist, still, b = zeros(T, n), zeros(T, n), zeros(T, n), Buffers{T}(n)
    last, change = zeros(T, n), zeros(T, n)
    deadzone(e, i) = e - clamp(e, -reg.dead_ccw[i], reg.dead_cw[i])
    for i in 1:n   # the D term's memory starts from the first error
        last[i] = deadzone(st_round(command_at(t, columns[i], t[1] - servos[i].delay) * counts) - st_round(q[i] * counts), i)
    end
    tick = 0
    for sample in 1:length(t)-1
        substeps = max(1, ceil(Int, (t[sample+1] - t[sample]) / step - 1e-9))
        h = (t[sample+1] - t[sample]) / substeps
        for k in 0:substeps-1
            time = t[sample] + k * h
            refresh = tick % period == 0
            tick += 1
            for i in 1:n
                s = servos[i]
                e = deadzone(st_round(command_at(t, columns[i], time - s.delay) * counts) - st_round(q[i] * counts), i)
                if refresh
                    change[i] = e - last[i]
                    last[i] = e
                end
                out = reg.P[i] * e / 4 + reg.D[i] * change[i] / 8
                out += reg.bias[i] * sign(plain(out))      # a relay: no derivative
                out = clamp(out, -reg.torque_limit[i], reg.torque_limit[i])
                share_of_full = out / 1000
                supply = volts === nothing ? one(T) : volts[sample, i] / reg.volts
                wanted = s.tau * supply * share_of_full - s.kemf * v[i]
                free = abs(wanted) < s.limit
                drive[i] = clamp(wanted, -s.limit, s.limit) - s.damping * v[i]
                # friction and the motor's speed terms are taken implicitly, as in simulate_arm's semi-implicit solver
                share = tanh(v[i] / STEP_SMOOTHING)
                drive[i] -= s.friction * share
                slope = s.friction * (1 - share^2) / STEP_SMOOTHING
                resist[i] = s.armature + h * (s.damping + slope + (free ? s.kemf : zero(T)))
                duty === nothing || (duty[sample, i] = plain(share_of_full))
            end
            pose!(b, arm, q)
            drive .-= inverse_dynamics!(b, arm, v, still)
            inertia = mass_matrix!(b, arm)
            for i in 1:n
                inertia[i, i] += resist[i]
            end
            v .+= h .* solve_spd!(inertia, drive)
            q .+= h .* v
            all(isfinite, q) || return nothing
        end
        angles[sample+1, :] .= q
    end
    return angles
end

"""
Result of [`fit_firmware`](@ref).

- `servos`: fitted `FirmwareServo` of every joint
- `registers`: the registers the fit used (not fitted)
- `rmse`: error left per joint, rad
- `converged`: whether the optimizer reported convergence

# Examples

```julia
result = fit_firmware(arm, logs; start = servos)
result.servos[2].tau    # N m at full drive
result.rmse             # error left per joint, rad
```
"""
struct FirmwareFitResult
    servos::Vector{FirmwareServo{Float64}}
    registers::FirmwareRegisters
    rmse::Vector{Float64}
    converged::Bool
end

"""
    fit_firmware(arm, logs; start, registers = FirmwareRegisters(), window = 10.0, max_delay = 0.2,
                 iterations = 40, tolerance = 1e-4)

Fit the motor and friction values of every joint (`tau`, `kemf`, `damping`, `friction`, `limit`,
`delay`) and one rotor inertia shared by all joints, with the controller taken from `registers`
instead of fitted. Same count of values as [`fit_arm`](@ref) with `tie_armature = true`.

`logs` are as for `fit_arm` (fields `t`, `commands`, `angles`), optionally with `volts` (one column
per joint, the measured supply voltage). Every log is ramped once at `registers.acceleration`, then
cut into pieces of `window` seconds, simulated in parallel (start Julia with `-t auto`). `start` is
one `FirmwareServo` or `JointServo` per joint; a `JointServo` starts at `tau = 3` N m.

The search is Levenberg-Marquardt with ForwardDiff through the rounding (see
[`simulate_firmware`](@ref)). It is 1.5 to 3 times slower than `fit_arm` on the same logs.

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "python", "actuatorid")
arm, _ = load_arm(joinpath(folder, "so101.toml"))
names, start = load_servos(joinpath(folder, "so101_start.toml"))
logs = [load_log_matrix(path, names) for path in ["mid_steps.csv", "side_random1.csv"]]
result = fit_firmware(arm, logs; start)
save_firmware("my_arm.toml", names, result.servos, result.registers)
```
"""
function fit_firmware(arm::Arm, logs::AbstractVector; start, registers::FirmwareRegisters = FirmwareRegisters(), window = 10.0,
        max_delay = 0.2, iterations = 40, tolerance = 1e-4)
    n = length(arm)
    length(start) == n || throw(ArgumentError("need one start value per joint"))
    start = [s isa FirmwareServo ? s : FirmwareServo(s) for s in start]
    pieces = reduce(vcat, map(logs) do log
        size(log.commands) == size(log.angles) == (length(log.t), n) ||
            throw(ArgumentError("commands and angles must have one row per sample and one column per joint"))
        volts = hasproperty(log, :volts) ? log.volts : nothing
        ramped = firmware_ramp(log.t, log.commands, log.angles[1, :], registers.acceleration)
        map(windows((; t = log.t, commands = ramped, angles = log.angles), window)) do piece
            a, b = searchsortedfirst(log.t, piece.t[1]), searchsortedfirst(log.t, piece.t[end])
            (; piece..., volts = volts === nothing ? nothing : volts[a:b, :])
        end
    end)
    own = (:tau, :kemf, :damping, :friction, :limit, :delay)
    decode(name, x) = name === :delay ? max_delay / (1 + exp(-x)) : exp(x)
    function servos_of(x)
        rotor = exp(x[end])
        return map(1:n) do joint
            values = map(FIRMWARE_FIELDS) do name
                name === :armature && return rotor
                decode(name, x[(joint-1)*length(own)+findfirst(==(name), own)])
            end
            FirmwareServo(values...)
        end
    end
    simulated(servos) = fetch.([Threads.@spawn simulate_firmware(arm, servos, p.t, p.commands; registers, angles0 = p.angles[1, :],
        velocities0 = p.velocities0, volts = p.volts, ramp = false) for p in pieces])
    measured = reduce(vcat, [vec(p.angles) for p in pieces])
    function residual(x)
        models = simulated(servos_of(x))
        any(isnothing, models) && return fill(oftype(x[1], 1e3), length(measured))
        return reduce(vcat, [vec(m) for m in models]) .- measured
    end
    x0 = [arm_encode(name, getfield(start[joint], name), max_delay) for joint in 1:n for name in own]
    push!(x0, log(sort([s.armature for s in start])[n÷2+1]))
    x, _, converged = levenberg_marquardt(residual, x0; iterations, tolerance, chunk = min(length(x0), 14))
    servos = servos_of(x)
    models = simulated(servos)
    samples = sum(length(p.t) for p in pieces)
    rmse = any(isnothing, models) ? fill(Inf, n) :
           [sqrt(sum(sum(abs2, m[:, i] .- p.angles[:, i]) for (m, p) in zip(models, pieces)) / samples) for i in 1:n]
    return FirmwareFitResult(servos, registers, rmse, converged)
end

fit_firmware(arm::Arm, t, commands, angles; kwargs...) = fit_firmware(arm, [(; t, commands, angles)]; kwargs...)

"""
    save_firmware(path, names, servos, registers = FirmwareRegisters())

Write firmware-model values to a TOML file: `model = "firmware"`, the registers in a `[registers]`
table (one array per register) and one `[[joint]]` table per joint with the fields of
[`FirmwareServo`](@ref). [`load_firmware`](@ref) reads it back; [`load_registers`](@ref) reads only
the registers. `load_servos` and the exports refuse such a file.

# Examples

```julia
using ActuatorID
names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
servos = [FirmwareServo(; tau = 3.0, limit = 2.0, armature = 0.02) for _ in names]
save_firmware("my_arm.toml", names, servos)
names, servos, registers = load_firmware("my_arm.toml")
```
"""
function save_firmware(path, names, servos, registers::FirmwareRegisters = FirmwareRegisters())
    number(v) = isfinite(v) ? @sprintf("%.10g", v) : v > 0 ? "inf" : "-inf"
    exact(v) = isfinite(v) ? @sprintf("%.17g", v) : v > 0 ? "inf" : "-inf"   # registers read back bit for bit
    open(path, "w") do io
        println(io, "model = \"firmware\"\n\n[registers]")
        for field in REGISTER_FIELDS
            println(io, field, " = [", join(exact.(getfield(registers, field)), ", "), "]")
        end
        println(io, "d_period = ", registers.d_period)
        println(io, "counts = ", exact(registers.counts))
        println(io, "volts = ", exact(registers.volts))
        for (name, s) in zip(names, servos)
            println(io, "\n[[joint]]\nname = \"$name\"")
            for field in FIRMWARE_FIELDS
                println(io, field, " = ", number(getfield(s, field)))
            end
        end
    end
    return path
end

"""
    load_registers(path)

Registers from a TOML file: the `[registers]` table of a file written by [`save_firmware`](@ref), or
a file with the same keys at the top (`P = [16, 32, 32, 16, 16, 16]`, ...). A missing key keeps the
SO-101 follower's value ([`FirmwareRegisters`](@ref)).

# Examples

```julia
using ActuatorID
write("half_p.toml", "P = [8, 16, 16, 8, 8, 8]\\n")
load_registers("half_p.toml").P   # [8, 16, 16, 8, 8, 8]; D, bias, ... as on the SO-101
```
"""
function load_registers(path)
    data = TOML.parsefile(path)
    table = get(data, "registers", data)
    known = (REGISTER_FIELDS..., :d_period, :counts, :volts)
    options = (Symbol(k) => v for (k, v) in table if Symbol(k) in known)
    return FirmwareRegisters(; options...)
end

"""
    load_firmware(path)

Joint names, `FirmwareServo` values and registers from a file written by [`save_firmware`](@ref).

# Examples

```julia
using ActuatorID
names, servos, registers = load_firmware("my_arm.toml")
servos[1].tau, registers.P
```
"""
function load_firmware(path)
    data = TOML.parsefile(path)
    get(data, "model", nothing) == "firmware" || throw(ArgumentError("$path holds no firmware-model values: read it with load_servos"))
    joints = data["joint"]
    servos = [FirmwareServo((Float64(joint[String(field)]) for field in FIRMWARE_FIELDS)...) for joint in joints]
    return [joint["name"] for joint in joints], servos, load_registers(path)
end

const NO_EXPORT = "the firmware model has no faithful MuJoCo, URDF or Isaac Lab form: those simulators have no " *
                  "integer-count servo loop with a dead zone, start-force bias and D refreshed every few ticks. " *
                  "Fit the default model (fit_arm) to export, or simulate with simulate_firmware"

mujoco_xml(names, servos::AbstractVector{<:FirmwareServo}; kwargs...) = throw(ArgumentError(NO_EXPORT))
urdf_xml(names, servos::AbstractVector{<:FirmwareServo}) = throw(ArgumentError(NO_EXPORT))
