# Turning fitted values into something a simulator can read.

"""
    JointServo(p::ServoParams, inertia; link_inertia = 0)

Physical values from a single-joint fit. `inertia` is everything the joint moves,
in kg m², rotor included; a single-joint fit only knows values relative to it.
`link_inertia` is the part that belongs to the links, so the rest is the rotor.

# Examples

```julia
using ActuatorID, Random
p = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 1.0, limit = 60.0, delay = 0.01)
log = synthetic_log(p; rng = Xoshiro(1))
result = fit(log.t, log.command, log.angle)
servo = JointServo(result.params, 0.03; link_inertia = 0.01)
servo.kp         # result.params.k * 0.03, N m/rad
servo.armature   # 0.03 - 0.01 = 0.02 kg m², the rotor
```
"""
function JointServo(p::ServoParams, inertia::Real; link_inertia = 0.0)
    return JointServo(; kp = p.k * inertia, kv = p.kv * inertia, damping = p.b * inertia,
        friction = p.c * inertia, limit = p.limit * inertia, delay = p.delay,
        armature = inertia - link_inertia)
end

number(value) = @sprintf("%.6g", value)

"""
    mujoco_xml(names, servos; timestep = 0.002)

MuJoCo XML for fitted joints: the `armature`, `damping` and `frictionloss` attributes
of each joint, and a position actuator with the fitted gains, force range and command
delay. Copy the attributes onto the joints of your model and the actuators into its
`<actuator>` block. The delay uses MuJoCo's `delay` and `nsample` attributes (MuJoCo 3.5
and newer), with a buffer sized for `timestep`, your model's timestep in seconds; on
older versions, and for MJX, which ignores them, remove both and delay the commands yourself. After a reset, fill the
buffer with the current command (`actuatorid.sim.prime` in Python), or the arm sees
zeros for the length of the delay. A load-dependent gain (`kp_load`) has no MuJoCo
attribute: `kp` is the gain with no gravity load, and `kp_load` is listed in a comment
for `actuatorid.sim.LoadDependentGain`.

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
names, servos = load_servos(joinpath(folder, "start.toml"))
log = load_log_matrix(joinpath(folder, "log.csv"), names)
print(mujoco_xml(names, servos; timestep = 0.002))
# <!-- joint attributes -->
# <joint name="shoulder_pan" armature="0.0285337" damping="0.585819" frictionloss="0.0415461"/>
# ...
# <actuator>
#   <position ...
```
"""
function mujoco_xml(names, servos; timestep = 0.002)
    io = IOBuffer()
    println(io, "<!-- joint attributes -->")
    for (name, s) in zip(names, servos)
        println(io, """<joint name="$name" armature="$(number(s.armature))" damping="$(number(s.damping))" frictionloss="$(number(s.friction))"/>""")
    end
    println(io, "<actuator>")
    for (name, s) in zip(names, servos)
        range = isfinite(s.limit) ? """ forcerange="-$(number(s.limit)) $(number(s.limit))\"""" : ""
        delay = s.delay > 0 ? """ delay="$(number(s.delay))" nsample="$(ceil(Int, s.delay / timestep - 1e-9) + 1)\"""" : ""
        load = iszero(s.kp_load) ? "" : "  <!-- kp_load $(number(s.kp_load)) 1/(N m), not a MuJoCo attribute -->"
        println(io, """  <position name="$name" joint="$name" kp="$(number(s.kp))" kv="$(number(s.kv))"$range$delay/>$load""")
    end
    println(io, "</actuator>")
    return String(take!(io))
end

"""
    urdf_xml(names, servos)

URDF fragments for fitted joints: `<dynamics>` with damping and friction and the
effort limit. URDF has no fields for motor gains, rotor inertia or delay.

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
names, servos = load_servos(joinpath(folder, "start.toml"))
log = load_log_matrix(joinpath(folder, "log.csv"), names)
print(urdf_xml(names, servos))
# <!-- joint shoulder_pan -->
# <dynamics damping="0.585819" friction="0.0415461"/>
# <limit effort="3.36735"/>  <!-- keep your lower, upper and velocity -->
# ...
```
"""
function urdf_xml(names, servos)
    io = IOBuffer()
    for (name, s) in zip(names, servos)
        println(io, """<!-- joint $name -->""")
        println(io, """<dynamics damping="$(number(s.damping))" friction="$(number(s.friction))"/>""")
        isfinite(s.limit) && println(io, """<limit effort="$(number(s.limit))"/>  <!-- keep your lower, upper and velocity -->""")
    end
    return String(take!(io))
end

"""
    save_servos(path, names, servos)

Write fitted joint values to a TOML file, one `[[joint]]` table each, with the same
field names as [`JointServo`](@ref). `load_servos` reads it back.

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
names, servos = load_servos(joinpath(folder, "start.toml"))
log = load_log_matrix(joinpath(folder, "log.csv"), names)
save_servos("my_arm.toml", names, servos)
names, servos = load_servos("my_arm.toml")
```
"""
function save_servos(path, names, servos)
    open(path, "w") do io
        for (name, s) in zip(names, servos)
            println(io, "[[joint]]\nname = \"$name\"")
            for field in fieldnames(JointServo)
                value = getfield(s, field)
                println(io, field, " = ", isfinite(value) ? @sprintf("%.10g", value) : "inf")
            end
            println(io)
        end
    end
    return path
end

"""
    load_servos(path)

Read joint names and values written by [`save_servos`](@ref).

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
names, servos = load_servos(joinpath(folder, "start.toml"))
names       # ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
servos[1]   # JointServo of the shoulder pan
```
"""
function load_servos(path)
    data = TOML.parsefile(path)
    get(data, "model", nothing) == "firmware" && throw(ArgumentError("$path holds firmware-model values: read it with load_firmware"))
    joints = data["joint"]
    # files written before kp_load existed have no such key: zero, one gain for every load
    servos = [JointServo((Float64(field === :kp_load ? get(joint, "kp_load", 0.0) : joint[String(field)]) for field in fieldnames(JointServo))...)
              for joint in joints]
    return [joint["name"] for joint in joints], servos
end
