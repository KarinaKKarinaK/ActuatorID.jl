"""
    JointServo(; kp, kv = 0, damping = 0, friction = 0, limit = Inf, delay = 0, armature = 0, kp_load = 0)

Motor and friction values of one joint of an arm, in physical units.

- `kp`: position gain, N m/rad
- `kv`: velocity gain, N m s/rad
- `damping`: viscous friction, N m s/rad
- `friction`: Coulomb friction, N m
- `limit`: torque limit of the motor, N m
- `delay`: time between a command and the motor acting on it, s
- `armature`: inertia of the rotor seen at the joint, kg m²
- `kp_load`: how fast the position gain falls with the gravity torque on the joint,
  1/(N m). The gain in use is `kp * exp(-kp_load * |gravity torque|)`, the gravity
  torque taken at the current pose with the arm at rest. Zero (the default) keeps one
  gain for every load. It is fitted only when `free` names it, and MuJoCo's position
  actuator cannot hold it: see `actuatorid.sim.LoadDependentGain` in Python.

# Examples

```jldoctest
julia> s = JointServo(; kp = 18.0, damping = 0.6, friction = 0.05, limit = 3.3, armature = 0.028);

julia> s.kp, s.limit
(18.0, 3.3)
```
"""
struct JointServo{T<:Real}
    kp::T
    kv::T
    damping::T
    friction::T
    limit::T
    delay::T
    armature::T
    kp_load::T
end

JointServo(values::Vararg{Real,8}) = JointServo(promote(values...)...)
JointServo(values::Vararg{Real,7}) = JointServo(values..., zero(values[1]))

function JointServo(; kp, kv = 0.0, damping = 0.0, friction = 0.0, limit = Inf, delay = 0.0, armature = 0.0, kp_load = 0.0)
    return JointServo(kp, kv, damping, friction, limit, delay, armature, kp_load)
end

# Position gain at a gravity torque `g` on the joint, N m.
effective_kp(s::JointServo, g) = iszero(s.kp_load) ? s.kp : s.kp * exp(-s.kp_load * abs(g))

# Gravity torque on every joint at the angles `q`, or `nothing` if no gain depends on it.
gravity_torques(arm, servos, q) = all(s -> iszero(s.kp_load), servos) ? nothing : bias_forces(arm, q, zero(q))
kp_at(s, gravity, i) = gravity === nothing ? s.kp : effective_kp(s, gravity[i])

"""
    load_log_matrix(path, names)

Read a log of several joints: a CSV with a column `t` and, for every joint name,
the columns `command_<name>` and `angle_<name>`. Returns `t` and two matrices with
one row per sample and one column per joint.

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
names = [joint["name"] for joint in joints]
log = load_log_matrix(joinpath(folder, "log.csv"), names)
keys(log)            # (:t, :commands, :angles)
size(log.commands)   # (5001, 6)
```
"""
function load_log_matrix(path, names)
    lines = filter(!isempty, strip.(readlines(path)))
    header = strip.(split(lines[1], ','))
    rows = [parse.(Float64, split(line, ',')) for line in lines[2:end]]
    function column(name)
        i = findfirst(==(name), header)
        i === nothing && throw(ArgumentError("$path has no column named $name"))
        return [row[i] for row in rows]
    end
    commands = reduce(hcat, [column("command_" * name) for name in names])
    angles = reduce(hcat, [column("angle_" * name) for name in names])
    return (; t = column("t"), commands, angles)
end

# State is [angles; speeds]. Each motor pulls its joint toward its delayed command;
# the rigid body dynamics couple the joints through the mass matrix and the bias forces.
function arm!(dx, x, (arm, servos, t, commands, ramp), τ)
    n = length(arm)
    q, qd = view(x, 1:n), view(x, n+1:2n)
    gravity = gravity_torques(arm, servos, collect(q))
    drive = map(1:n) do i
        s = servos[i]
        target = command_at(t, view(commands, :, i), τ - s.delay, ramp[i])
        motor = clamp(kp_at(s, gravity, i) * (target - q[i]) - s.kv * qd[i], -s.limit, s.limit)
        motor - s.damping * qd[i] - s.friction * tanh(qd[i] / COULOMB_SMOOTHING)
    end
    inertia = mass_matrix(arm, q) + Diagonal([s.armature for s in servos])
    dx[1:n] .= qd
    dx[n+1:2n] .= inertia \ (drive .- bias_forces(arm, q, qd))
    return nothing
end

"""
    firmware_ramp(t, commands, angles0, acceleration)

The goal a servo firmware with an acceleration limit actually tracks: it moves toward each
command as fast as it can while still able to stop on it, never speeding up or slowing down
faster than `acceleration` (rad/s², one number or one per joint, `Inf` for a joint without a
limit), starting at `angles0` at rest. The SO-101's servos do this at about 39 rad/s²; it depends
on their registers (hardware/results/acceleration_registers.md).

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
names, servos = load_servos(joinpath(folder, "start.toml"))
log = load_log_matrix(joinpath(folder, "log.csv"), names)
goal = firmware_ramp(log.t, log.commands, log.angles[1, :], 39.0)
size(goal)   # (5001, 6), what the motors track
```
"""
function firmware_ramp(t, commands, angles0, acceleration; step = 0.001)
    T = promote_type(eltype(commands), Float64)
    out = similar(commands, T)
    for j in axes(commands, 2)
        a = limit_of(acceleration, j)
        if !isfinite(a)
            out[:, j] .= commands[:, j]
            continue
        end
        s, v = T(ForwardDiff.value(angles0[j])), zero(T)
        out[1, j] = s
        for k in 2:length(t)
            substeps = max(1, round(Int, (t[k] - t[k-1]) / step))
            h = (t[k] - t[k-1]) / substeps
            for _ in 1:substeps
                e = commands[k-1, j] - s
                # no faster than closes the gap in one step, so it settles instead of chattering
                # (min written as a branch: sqrt has no derivative at a zero gap, sign none at all)
                change = (abs(e) <= 2a * h^2 ? e / h : sign(e) * sqrt(2a * abs(e))) - v
                # ForwardDiff through `commands`: a speed at the acceleration limit is taken as not depending
                # on them. The exact derivative grows without bound over repeated moves; this one stays
                # between 0 and 1. The values are unchanged.
                v = abs(change) <= a * h ? v + change : T(ForwardDiff.value(v + clamp(change, -a * h, a * h)))
                s += v * h
            end
            out[k, j] = s
        end
    end
    return out
end

limit_of(acceleration, j) = acceleration === nothing ? Inf : acceleration isa Number ? acceleration : acceleration[j]

# Which joints hold their command until the next sample. A ramped goal moves all the time, so
# between samples it is read off a straight line: holding it too would lag half a sample, and
# a fit would hide that in delays that are too short.
held(hold::Bool, acceleration, n) = [hold && !isfinite(limit_of(acceleration, j)) for j in 1:n]
held(hold, acceleration, n) = hold

"""
    simulate_arm(arm, servos, t, commands; angles0 = commands[1, :], hold = false,
                 solver = :adaptive, step = 0.001)

Angles of all joints at the times `t`, one column per joint, when `commands` holds
the commanded angle of every joint (one row per sample). Returns `nothing` if the
solver fails.

`solver = :adaptive` is an explicit Runge-Kutta method with error control. It is
accurate but slow when the motors are stiff, as on industrial arms.
`solver = :semi_implicit` takes fixed steps of at most `step` seconds and treats the
velocity terms implicitly, as physics engines do (Todorov et al. 2012). It stays
stable however stiff the damping is and is several times faster; its error shrinks
in proportion to `step`.
`solver = :stick_slip` takes the same steps but treats Coulomb friction as static
friction, as MuJoCo and BAM do: a joint whose push is below the friction stops dead
instead of creeping. With `hold = true` each command acts through the whole step, as
in MuJoCo. Values meant for MuJoCo, from logs of a gearbox that sticks, fit it more closely.

`acceleration` (rad/s²) puts the servo firmware's own ramp ([`firmware_ramp`](@ref)) between
the commands and the motors. On the SO-101 (39 rad/s²) it cuts the
error on held-out step moves by a third (hardware/results/so101_firmware_ramp.md).

`drive_gain`, one value per joint in 1/rad (fixed-step solvers only), switches to the
motor of a hobby servo: the firmware's drive is `drive_gain * (target - angle)`, at most
full, and the back-EMF acts on top of it, so the torque is
`clamp(kp * (target - angle), ±kp / drive_gain) - kv * speed` and `limit` is not used.
The servo reports that drive as its load, so `drive_gain` can be read off a log.
On the SO-101 it fits worse than one torque limit (hardware/results/so101_drive.md): the
limit there is a current limit, not full drive.

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
names, servos = load_servos(joinpath(folder, "start.toml"))
log = load_log_matrix(joinpath(folder, "log.csv"), names)
angles = simulate_arm(arm, servos, log.t, log.commands; angles0 = log.angles[1, :], solver = :semi_implicit)
size(angles)   # (5001, 6), rad
```
"""
function simulate_arm(arm::Arm, servos, t, commands; angles0 = commands[1, :], velocities0 = nothing, tol = 1e-7,
        hold = false, solver = :adaptive, step = 0.001, drive_gain = nothing, acceleration = nothing)
    n = length(arm)
    acceleration === nothing || (commands = firmware_ramp(t, commands, angles0, acceleration))
    size(commands) == (length(t), n) ||
        throw(ArgumentError("commands must have one row per sample and one column per joint"))
    length(servos) == n || throw(ArgumentError("need one JointServo per joint"))
    T = promote_type(typeof(servos[1].kp), eltype(commands), eltype(angles0), Float64)
    ramp = [h ? HOLD_RAMP : 1.0 for h in held(hold, acceleration, n)]
    v0 = velocities0 === nothing ? zeros(T, n) : T.(velocities0)
    solver in (:semi_implicit, :stick_slip) &&
        return semi_implicit(arm, servos, t, commands, T.(angles0), v0, ramp, step, solver === :stick_slip, drive_gain)
    drive_gain === nothing || throw(ArgumentError("drive_gain needs solver = :semi_implicit or :stick_slip"))
    solver === :adaptive || throw(ArgumentError("solver must be :adaptive, :semi_implicit or :stick_slip, got $solver"))
    x0 = vcat(T.(angles0), v0)
    problem = ODEProblem(arm!, x0, (t[1], t[end]), (arm, servos, t, commands, ramp))
    solution = quiet_solve(problem, t, tol)
    solution === nothing && return nothing
    return permutedims(reduce(hcat, [x[1:n] for x in solution]))
end

# Below this speed, in rad/s, friction lets a joint creep. The fixed-step solvers take friction
# implicitly, so they can be ten times sharper than the adaptive one, and closer to MuJoCo,
# which holds a stuck joint.
const STEP_SMOOTHING = 0.005

# Fixed steps with the speed-dependent forces taken at the end of the step: joint
# damping always, and the motor's velocity gain while the motor is below its limit.
function semi_implicit(arm, servos, t, commands, q, v, ramp, step, stick = false, drive_gain = nothing)
    n = length(arm)
    T = eltype(q)
    angles = Matrix{T}(undef, length(t), n)
    angles[1, :] .= q
    columns = [view(commands, :, i) for i in 1:n]
    drive, resist, still, b = zeros(T, n), zeros(T, n), zeros(T, n), Buffers{T}(n)
    for sample in 1:length(t)-1
        substeps = max(1, ceil(Int, (t[sample+1] - t[sample]) / step - 1e-9))
        h = (t[sample+1] - t[sample]) / substeps
        for k in 0:substeps-1
            time = t[sample] + k * h
            gravity = gravity_torques(arm, servos, q)
            for i in 1:n
                s = servos[i]
                push = kp_at(s, gravity, i) * (command_at(t, columns[i], time - s.delay + (stick ? h / 2 : zero(h)), ramp[i]) - q[i])
                if drive_gain === nothing
                    wanted = push - s.kv * v[i]
                    free = abs(wanted) < s.limit
                    drive[i] = clamp(wanted, -s.limit, s.limit) - s.damping * v[i]
                else
                    # a servo's motor: the drive saturates, the back-EMF always acts
                    cap = s.kp / drive_gain[i]
                    free = true
                    drive[i] = clamp(push, -cap, cap) - (s.kv + s.damping) * v[i]
                end
                # friction changes steeply around zero speed, so its slope is taken implicitly
                # too; without that a light joint with strong friction is unstable
                slope = zero(T)
                if !stick
                    share = tanh(v[i] / STEP_SMOOTHING)
                    drive[i] -= s.friction * share
                    slope = s.friction * (1 - share^2) / STEP_SMOOTHING
                end
                resist[i] = s.armature + h * (s.damping + slope + (free ? s.kv : zero(s.kv)))
            end
            pose!(b, arm, q)
            drive .-= inverse_dynamics!(b, arm, v, still)
            inertia = mass_matrix!(b, arm)
            for i in 1:n
                inertia[i, i] += resist[i]
                resist[i] = inertia[i, i]     # kept for the friction below: the solve overwrites it
            end
            v .+= h .* solve_spd!(inertia, drive)
            if stick
                # static friction: it removes up to `cap` of speed per step and stops a joint
                # that has less. Simplification: per joint, through the diagonal of the inertia;
                # a coupled friction solve as in MuJoCo if a light arm needs it
                for i in 1:n
                    cap = h * servos[i].friction / resist[i]
                    v[i] = abs(v[i]) <= cap ? zero(T) : v[i] - cap * sign(v[i])
                end
            end
            q .+= h .* v
            all(isfinite, q) || return nothing
        end
        angles[sample+1, :] .= q
    end
    return angles
end

"""
Result of [`fit_arm`](@ref).

- `servos`: fitted values of every joint, in physical units
- `stderr`: one standard error per value; `Inf` if the log does not pin it down,
  `NaN` if it was not fitted
- `free`: names of the fitted values
- `rmse`: error left per joint, rad
- `converged`: whether the optimizer reported convergence

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
names, servos = load_servos(joinpath(folder, "start.toml"))
log = load_log_matrix(joinpath(folder, "log.csv"), names)
w = 1:500
result = fit_arm(arm, log.t[w], log.commands[w, :], log.angles[w, :];
                 start = servos, free = (:kp, :damping), solver = :semi_implicit, iterations = 5)
result.free             # [:kp, :damping]
result.servos[2].kp     # 16.5 N m/rad
result.rmse             # error left per joint, rad
```
"""
struct ArmFitResult
    servos::Vector{JointServo{Float64}}
    stderr::Vector{JointServo{Float64}}
    free::Vector{Symbol}
    rmse::Vector{Float64}
    converged::Bool
end

const SERVO_FIELDS = fieldnames(JointServo)
# what `fit_arm` fits unless told otherwise: the load-dependent gain is opt-in
const DEFAULT_FREE = filter(!=(:kp_load), SERVO_FIELDS)

# Same idea as for one joint: logs keep values positive, a logistic bounds the delay.
# `kp_load` starts at zero and may take either sign, so it is fitted as it is.
arm_decode(name, x, max_delay) = name === :delay ? max_delay / (1 + exp(-x)) : name === :kp_load ? x : exp(x)

function arm_encode(name, value, max_delay)
    name === :kp_load && return value
    name === :delay || return log(max(value, 1e-9))
    share = clamp(value / max_delay, 1e-4, 1 - 1e-4)
    return log(share / (1 - share))
end

# Servos with the free values taken from `x` (joint by joint) and the rest from `fixed`.
function servos_from(fixed, free, x, max_delay)
    per_joint = length(free)
    return map(eachindex(fixed)) do joint
        values = map(SERVO_FIELDS) do name
            i = findfirst(==(name), free)
            i === nothing ? getfield(fixed[joint], name) :
            arm_decode(name, x[(joint-1)*per_joint+i], max_delay)
        end
        JointServo(values...)
    end
end

"""
    gravity_amplitude(arm, joint, pose)

Largest gravity torque on `joint` as it turns through a full circle while the other
joints stay at `pose`, N m. Zero for a joint whose axis is vertical.

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
gravity_amplitude(arm, 2, zeros(6))   # 0.681 N m on the shoulder lift
gravity_amplitude(arm, 1, zeros(6))   # 0.0: the base turns about a vertical axis
```
"""
function gravity_amplitude(arm::Arm, joint, pose)
    torques = map(range(0, 2pi; length = 73)) do angle
        q = collect(float.(pose))
        q[joint] = angle
        bias_forces(arm, q, zero(q))[joint]
    end
    return (maximum(torques) - minimum(torques)) / 2
end

"""
    first_guess(arm, t, commands, angles; armature = nothing)

Starting values for [`fit_arm`](@ref), from one single-joint fit per joint.

A single-joint fit only gives values relative to the inertia. Gravity turns them into
physical units: the link masses are known, so the gravity torque on a joint is known
in newton metres, and its fitted size relative to the inertia gives the inertia.
Joints with almost no gravity load borrow the rotor inertia of the others.

If the rotor inertia is known, for example from a datasheet, pass it as `armature`
(kg m²). It then sets the scale directly. This is the way to go when gravity is too
weak to be seen, as on an arm with light links and heavy rotors.

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
names, servos = load_servos(joinpath(folder, "start.toml"))
log = load_log_matrix(joinpath(folder, "log.csv"), names)
w = 1:500
guess = first_guess(arm, log.t[w], log.commands[w, :], log.angles[w, :])
guess[2]   # a JointServo for the shoulder lift, the start for fit_arm
```
"""
function first_guess(arm::Arm, t, commands, angles; armature = nothing, hold = false)
    n = length(arm)
    pose = vec(sum(angles; dims = 1)) ./ size(angles, 1)
    links_only = diag(mass_matrix(arm, pose))
    fits = [fit(t, commands[:, i], angles[:, i]; gravity = true, hold) for i in 1:n]
    torques = [gravity_amplitude(arm, i, pose) for i in 1:n]
    loaded = [i for i in 1:n if torques[i] > 0.05 * maximum(torques)]
    if armature !== nothing
        return map(1:n) do i
            p = fits[i].params
            total = links_only[i] + armature
            JointServo(; kp = p.k * total, kv = p.kv * total, damping = p.b * total, friction = p.c * total,
                limit = p.limit * total, delay = p.delay, armature)
        end
    end
    inertia = fill(NaN, n)
    for i in loaded
        p = fits[i].params
        inertia[i] = torques[i] / hypot(p.gravity_sin, p.gravity_cos)
    end
    rotors = sort([max(inertia[i] - links_only[i], 1e-4) for i in loaded])
    rotor = isempty(rotors) ? 0.01 : rotors[(length(rotors)+1)÷2]
    return map(1:n) do i
        p = fits[i].params
        total = isnan(inertia[i]) ? links_only[i] + rotor : inertia[i]
        JointServo(; kp = p.k * total, kv = p.kv * total, damping = p.b * total, friction = p.c * total,
            limit = p.limit * total, delay = p.delay, armature = max(total - links_only[i], 1e-4))
    end
end

# A log cut into pieces of at most `window` seconds. Every piece starts from the measured
# angles, and from the speed the measured angles show around its first sample, so a
# long log costs no more per second than a short one and its pieces fit in parallel.
function windows(log, window)
    t = log.t
    n = size(log.angles, 2)
    own = hasproperty(log, :arm) ? log.arm : nothing              # a log may bring its own arm, say one with a payload
    isfinite(window) && t[end] - t[1] > window ||
        return [(; t, commands = log.commands, angles = log.angles, velocities0 = nothing, arm = own)]
    count = ceil(Int, (t[end] - t[1]) / window)
    edges = [searchsortedfirst(t, t[1] + k * (t[end] - t[1]) / count) for k in 0:count]
    edges[end] = length(t)
    return map(1:count) do k
        a, b = edges[k], edges[k+1]
        before, after = max(a - 4, 1), min(a + 4, length(t))
        speed = k == 1 ? nothing : [(log.angles[after, i] - log.angles[before, i]) / (t[after] - t[before]) for i in 1:n]
        (; t = t[a:b], commands = log.commands[a:b, :], angles = log.angles[a:b, :], velocities0 = speed, arm = own)
    end
end

"""
    fit_arm(arm, t, commands, angles; start = first_guess(arm, t, commands, angles),
            free = (all fields but kp_load), tie_armature = false, max_delay = 0.2, iterations = 50)

Fit the motors of all joints together, with the rigid body dynamics of the arm
coupling them. `commands` and `angles` have one row per sample and one column per
joint, in radians; `t` is in seconds. The arm should be at rest when the log starts.
Several logs can be fitted together: pass a vector of logs with the fields `t`,
`commands` and `angles`, as [`load_log_matrix`](@ref) returns them.

Because the link masses in `arm` are known, gravity gives the torque scale, so the
results are in physical units and include the rotor inertia of every joint. A joint
that gravity does not load, such as a base joint with a vertical axis, has no such
reference of its own. If all joints use the same motor, set `tie_armature = true`:
one rotor inertia is then fitted for all of them, which gives those joints their scale.

Set `hold = true` if every command was kept until the next sample, as servos do.
`solver` and `step` are passed to [`simulate_arm`](@ref); `solver = :semi_implicit`
is several times faster and the one to use for stiff motors.

A log may have a field `arm` of its own, used for that log in place of `arm`: the
same robot holding a known payload ([`with_payload`](@ref)). Fitting logs with and
without a payload together pins the position gain, which a single load cannot.

The search stops after `iterations`, or when a step improves the squared error by less than
the share `tolerance`. `errors = false` skips the standard errors (`NaN`), which cost about one
step of the search.

`prior`, in rad, adds a weak pull toward `prior_at` (default `start`): each value's log, or the
delay's logit, away from it costs as much as `prior` rad RMS of error on every sample. It
settles the directions the logs leave flat (kv against damping while the torque limit is never
reached, a limit never reached, the torque scale of a light joint), where without it the end
point depends on round-off. `0` (the default) leaves it out.

`window`, in seconds, cuts every longer log into pieces that start from the measured
angles and speed. The pieces are simulated in parallel (start Julia with `-t auto`), so
a minute of teleoperation fits about as fast per second as a short test move, and an
error early in a log cannot grow over the rest of it.

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
names, servos = load_servos(joinpath(folder, "start.toml"))
log = load_log_matrix(joinpath(folder, "log.csv"), names)
w = 1:500
result = fit_arm(arm, log.t[w], log.commands[w, :], log.angles[w, :];
                 start = servos, free = (:kp, :damping), solver = :semi_implicit, iterations = 5)
result.servos[2].kp   # 16.5 N m/rad
round.(result.rmse; sigdigits = 2)
# [4.6e-6, 0.011, 0.0042, 0.0016, 0.0002, 0.00044] rad
```
"""
function fit_arm(arm::Arm, t, commands, angles; kwargs...)
    return fit_arm(arm, [(; t, commands, angles)]; kwargs...)
end

function fit_arm(arm::Arm, logs::AbstractVector; hold = false, solver = :adaptive, step = 0.001,
        start = first_guess(arm, logs[1].t, logs[1].commands, logs[1].angles; hold),
        free = DEFAULT_FREE, tie_armature = false, max_delay = 0.2, iterations = 50, window = Inf, drive_gain = nothing,
        acceleration = nothing, tolerance = 1e-9, errors = true, prior = 0.0, prior_at = start)
    n = length(arm)
    for log in logs
        size(log.commands) == size(log.angles) == (length(log.t), n) ||
            throw(ArgumentError("commands and angles must have one row per sample and one column per joint"))
    end
    if acceleration !== nothing  # ramp each whole log once, before it is cut into windows
        logs = [merge(log, (; commands = firmware_ramp(log.t, log.commands, log.angles[1, :], acceleration))) for log in logs]
        hold = held(hold, acceleration, n)
        acceleration = nothing
    end
    logs = reduce(vcat, [windows(log, window) for log in logs])
    # all joint angles of all logs, simulated with the given servos, one log per thread;
    # `nothing` if any log fails
    function simulated(servos, tol)
        models = fetch.([Threads.@spawn simulate_arm(something(log.arm, arm), servos, log.t, log.commands; angles0 = log.angles[1, :],
                             velocities0 = log.velocities0, tol, hold, solver, step, drive_gain, acceleration) for log in logs])
        return any(isnothing, models) ? nothing : models
    end
    measured = reduce(vcat, [vec(log.angles) for log in logs])
    free = collect(Symbol, free)
    drive_gain === nothing || filter!(!=(:limit), free)  # the drive gain sets the limit
    all(in(SERVO_FIELDS), free) || throw(ArgumentError("free must name fields of JointServo, got $free"))
    tied = tie_armature && :armature in free
    own = tied ? filter(!=(:armature), free) : free   # values every joint has for itself
    count = n * length(own)

    # servos from the optimizer's unbounded numbers
    function decoded(x)
        servos = servos_from(start, own, x, max_delay)
        tied || return servos
        shared = exp(x[end])
        return [JointServo(s.kp, s.kv, s.damping, s.friction, s.limit, s.delay, shared, s.kp_load) for s in servos]
    end
    # servos from the values themselves, for the error bars
    function from_values(q)
        return map(1:n) do joint
            values = map(SERVO_FIELDS) do name
                i = findfirst(==(name), own)
                i !== nothing ? q[(joint-1)*length(own)+i] :
                tied && name === :armature ? q[end] : getfield(start[joint], name)
            end
            JointServo(values...)
        end
    end

    function residual(x)
        servos = decoded(x)
        models = simulated(servos, 1e-6)
        models === nothing && return fill(oftype(servos[1].kp, 1e3), length(measured) + (iszero(prior) ? 0 : length(x)))
        misfit = reduce(vcat, [vec(model) for model in models]) .- measured
        # a weak pull toward the start, in the optimizer's log units: it decides the directions the
        # logs leave flat (kv against damping below the torque limit, a limit never reached, the
        # torque scale of a light joint), which otherwise end wherever round-off steers the search
        iszero(prior) && return misfit
        return vcat(misfit, (prior * sqrt(length(measured))) .* (x .- anchor))
    end
    function encoded(servos)
        x = [arm_encode(name, getfield(servos[joint], name), max_delay) for joint in 1:n for name in own]
        tied && push!(x, log(sort([s.armature for s in servos])[(n+1)÷2]))
        return x
    end
    x0, anchor = encoded(start), encoded(something(prior_at, start))
    x, _, converged = levenberg_marquardt(residual, x0; iterations, tolerance, chunk = min(length(x0), 14))

    servos = decoded(x)
    models = simulated(servos, 1e-7)
    samples = sum(length(log.t) for log in logs)
    rmse = [sqrt(sum(sum(abs2, model[:, i] .- log.angles[:, i]) for (model, log) in zip(models, logs)) / samples)
            for i in 1:n]
    errors || return ArmFitResult(servos, fill(JointServo(fill(NaN, 8)...), n), free, rmse, converged)

    # standard errors from the sensitivity of all joint angles to each fitted value
    q = [getfield(servos[joint], name) for joint in 1:n for name in own]
    tied && push!(q, servos[1].armature)
    function miss(q)
        models = simulated(from_values(q), 1e-6)
        models === nothing && return fill(oftype(q[1], NaN), length(measured))
        return reduce(vcat, [vec(model) for model in models]) .- measured
    end
    jacobian = ForwardDiff.jacobian(miss, q, ForwardDiff.JacobianConfig(miss, q, ForwardDiff.Chunk(min(length(q), 14))))
    # at a bound of the fit: a delay at either end of its range, a positive value at the floor of its log
    # (the clamps of `arm_encode`, with a little room for rounding)
    pinned = [name === :delay ? !(1.01e-4 < value / max_delay < 1 - 1.01e-4) : name !== :kp_load && value <= 1.01e-9
              for (name, value) in zip(vcat(repeat(own, n), tied ? [:armature] : Symbol[]), q)]
    bars = errors_from(jacobian, q, miss(q); pinned)
    stderr = map(1:n) do joint
        values = map(SERVO_FIELDS) do name
            i = findfirst(==(name), own)
            i !== nothing ? bars[(joint-1)*length(own)+i] :
            tied && name === :armature ? bars[end] : NaN
        end
        JointServo(values...)
    end
    return ArmFitResult(servos, stderr, free, rmse, converged)
end


"""
    fit_acceleration(arm, logs; candidates = (nothing, 20.0, 40.0, 80.0), screen = 8, iterations = 50, tolerance = 1e-4, kwargs...)

Whether the servos limit their acceleration, and at what. Every candidate (`nothing` = no
limit, otherwise rad/s²) gets a short [`fit_arm`](@ref) of `screen` iterations; the two that
leave the smallest error on the logs themselves are then fitted to the end, and the better one
is kept. No held-out data is used. `kwargs` go to `fit_arm`.

The servos of one arm need not agree. If another candidate leaves a joint at least a fifth less
error than the winner does, a limit per joint (`Inf` = none) is fitted to the end too, and kept
if it leaves less error over the whole arm.

Returns the chosen acceleration (one value, or one per joint), its fit, the error left
(rad RMS over all joints) after the short fit of everything tried, and the error left by the
candidates fitted to the end, best first: when the first two are close, the logs barely tell them apart. On the SO-101 here the
limit cuts held-out error by a third; on six public LeRobot datasets a fixed limit made it
worse, so fit it rather than assume it.

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
names, servos = load_servos(joinpath(folder, "start.toml"))
log = load_log_matrix(joinpath(folder, "log.csv"), names)
acceleration, result, screened, finished = fit_acceleration(arm, [log]; start = servos,
                                                           solver = :semi_implicit, hold = true)
acceleration   # the chosen limit, rad/s²: one value, one per joint, or nothing
finished       # [(limit, error left in rad), ...], best first
```
"""
function fit_acceleration(arm::Arm, logs; candidates = (nothing, 20.0, 40.0, 80.0), screen = 8, iterations = 50, tolerance = 1e-4,
        errors = true, kwargs...)
    logs = collect(logs)
    anchor = (; prior_at = get(kwargs, :start, nothing))  # with `prior`, every stage pulls toward the caller's start
    error_left(r) = sqrt(sum(abs2, r.rmse) / length(r.rmse))
    # standard errors only for the fit kept, below
    short(a; more...) = fit_arm(arm, logs; kwargs..., tolerance, errors = false, acceleration = a, iterations = min(screen, iterations), more...)
    limits = Any[candidates...]
    # the candidates are fitted side by side: each fit alone leaves threads idle between its windows
    fits = fetch.([Threads.@spawn short(a) for a in limits])
    best = argmin(error_left.(fits))
    pick = map(1:length(arm)) do j
        joint_errors = [r.rmse[j] for r in fits]
        minimum(joint_errors) < 0.8 * joint_errors[best] ? argmin(joint_errors) : best
    end
    # 8 iterations from a neutral start can rank two limits the wrong way round (the leader:
    # 80 ahead of 40 after the screen, 40 ahead once both finish), so the runner-up is finished too
    order = sortperm(error_left.(fits))
    finals = length(order) > 1 ? order[1:2] : [best]
    if !allequal(pick)  # every joint with its own limit, from the values found under that limit
        push!(limits, [something(limits[k], Inf) for k in pick])
        push!(fits, short(limits[end]; start = [fits[k].servos[j] for (j, k) in enumerate(pick)], anchor...))
        push!(finals, length(fits))
    end
    left = error_left.(fits)
    # a short fit is too rough to tell these apart: finish them all
    finished = iterations <= screen ? fits[finals] : fetch.([Threads.@spawn fit_arm(arm, logs; kwargs..., tolerance, errors = false,
        acceleration = limits[k], iterations = iterations - screen, start = fits[k].servos, anchor...) for k in finals])
    winner = argmin(error_left.(finished))
    best, result = finals[winner], finished[winner]
    if errors  # no further steps, only the standard errors at the values found
        bars = fit_arm(arm, logs; kwargs..., acceleration = limits[best], iterations = 0, start = result.servos).stderr
        result = ArmFitResult(result.servos, bars, result.free, result.rmse, result.converged)
    end
    ends = sort(collect(zip(limits[finals], error_left.(finished))); by = last)
    return limits[best], result, collect(zip(limits, left)), ends
end

"""
    fit_payload(arm, logs, held, masses; link = length(arm), at = arm.links[link].com, kwargs...)

Estimate the mass of a payload nobody weighed. `logs` are of the empty arm, `held` of
the arm holding the payload at the point `at` of `link`. Every mass in `masses` is
tried with [`fit_arm`](@ref) on all the logs together (`kwargs` go to it), and the one
that leaves the smallest error is refined on a parabola through its neighbours.

Returns the mass, the fit at the best mass tried, and the error left for every mass
(rad RMS over all joints). Only the product of mass and distance shows in the logs,
so the mass is as good as `at` is; and a flat error curve means the logs do not tell.

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
names = [joint["name"] for joint in joints]
bare = [load_log_matrix("bare.csv", names)]     # logs of the empty arm
held = [load_log_matrix("held.csv", names)]     # the same arm holding the payload
mass, result, errors = fit_payload(arm, bare, held, 0.0:0.05:0.3; solver = :semi_implicit)
mass     # estimated payload, kg
errors   # error left for every mass tried, rad
```
"""
function fit_payload(arm::Arm, logs, held, masses; link = length(arm), at = arm.links[link].com, kwargs...)
    fits = map(masses) do mass
        loaded = with_payload(arm, mass; link, at)
        fit_arm(arm, vcat(collect(logs), [(; t = log.t, commands = log.commands, angles = log.angles, arm = loaded) for log in held]); kwargs...)
    end
    errors = [sqrt(sum(abs2, result.rmse) / length(result.rmse)) for result in fits]
    best = argmin(errors)
    mass = float(masses[best])
    if 1 < best < length(masses)
        (a, b, c), (ea, eb, ec) = masses[best-1:best+1], errors[best-1:best+1]
        bend = (ea - eb) / ((a - b) * (a - c)) + (ec - eb) / ((c - b) * (c - a))     # second difference of the parabola
        slope = (ec - ea) / (c - a) - bend * ((c + a) / 2 - b)                        # its slope at b
        bend > 0 && (mass = clamp(b - slope / (2 * bend), a, c))
    end
    return (; mass, result = fits[best], errors)
end
