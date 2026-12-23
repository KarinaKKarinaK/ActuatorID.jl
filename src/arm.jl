"""
One rigid link of an arm and the hinge that carries it.

- `parent`: index of the link this one is attached to, 0 for the base
- `position`, `rotation`: where the link frame sits in the parent frame at zero angle
- `axis`: hinge axis in the link frame
- `mass`, `com`, `inertia`: mass, centre of mass and inertia about it, in the link frame

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
link = arm.links[2]
link.parent   # 1: carried by the first link
link.mass     # kg
```
"""
struct Link
    name::String
    parent::Int
    position::SVector{3,Float64}
    rotation::SMatrix{3,3,Float64,9}
    axis::SVector{3,Float64}
    mass::Float64
    com::SVector{3,Float64}
    inertia::SMatrix{3,3,Float64,9}
end

"""
A chain or tree of links with hinge joints, listed parents first, and the gravity vector.

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
length(arm)       # 6 joints
arm.links[1]      # the first Link
```
"""
struct Arm
    links::Vector{Link}
    gravity::SVector{3,Float64}
end

Base.length(arm::Arm) = length(arm.links)

# a TOML list of nine numbers, row by row, as a matrix
matrix(values) = SMatrix{3,3,Float64,9}(reshape(Float64.(values), 3, 3)')

"""
    load_arm(path)

Read an arm description written by `validation/mujoco_arm.py`. Returns the [`Arm`](@ref)
and the table of each joint, which also holds any reference motor values stored there.

# Examples

```jldoctest
julia> folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm");

julia> arm, joints = load_arm(joinpath(folder, "arm.toml"));

julia> length(arm), joints[1]["name"]
(6, "shoulder_pan")
```
"""
function load_arm(path)
    data = TOML.parsefile(path)
    joints = data["joint"]
    links = map(joints) do joint
        Link(joint["name"], joint["parent"], SVector{3}(Float64.(joint["position"])),
            matrix(joint["rotation"]), SVector{3}(Float64.(joint["axis"])), joint["mass"],
            SVector{3}(Float64.(joint["com"])), matrix(joint["inertia"]))
    end
    for (i, link) in enumerate(links)
        link.parent < i || throw(ArgumentError("links must be listed parents first"))
    end
    return Arm(links, SVector{3}(Float64.(data["gravity"]))), joints
end

"""
    with_payload(arm, mass; link = length(arm), at = arm.links[link].com)

The arm with a point mass of `mass` kg fixed to one link, at the point `at` in that
link's frame: an object held in the gripper, a camera, a tool. Logs recorded with and
without a known payload tell the motor's position gain apart from the values that
otherwise trade against it.

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
loaded = with_payload(arm, 0.1)               # 100 g in the gripper
bias_forces(loaded, zeros(6), zeros(6))[2]    # -0.811 N m on the shoulder lift, -0.539 without
```
"""
function with_payload(arm::Arm, mass; link = length(arm), at = arm.links[link].com)
    old = arm.links[link]
    at = SVector{3,Float64}(at)
    total = old.mass + mass
    com = (old.mass * old.com + mass * at) / total
    shifted(m, d) = m * (dot(d, d) * I - d * d')                 # parallel axis term of a mass at offset d
    inertia = old.inertia + shifted(old.mass, old.com - com) + shifted(mass, at - com)
    links = copy(arm.links)
    links[link] = Link(old.name, old.parent, old.position, old.rotation, old.axis, total, com, SMatrix{3,3,Float64,9}(inertia))
    return Arm(links, arm.gravity)
end

# rotation by `angle` about the unit vector `axis`
function hinge(axis, angle)
    s, c = sincos(angle)
    x, y, z = axis
    cross_matrix = @SMatrix [0 -z y; z 0 -x; -y x 0]
    return I + s * cross_matrix + (1 - c) * cross_matrix * cross_matrix
end

# What the rigid body algorithms below write to, so that a simulation taking a thousand steps
# a second allocates it once. `turn` is set by `pose!` and read by both algorithms.
struct Buffers{T}
    turn::Vector{SMatrix{3,3,T,9}}      # parent from link
    spin::Vector{SVector{3,T}}
    spin_rate::Vector{SVector{3,T}}
    origin_rate::Vector{SVector{3,T}}
    push::Vector{SVector{3,T}}
    twist::Vector{SVector{3,T}}
    torque::Vector{T}
    mass::Vector{T}                     # what each link carries, in its own frame: mass,
    moment::Vector{SVector{3,T}}        # first moment and
    inertia::Vector{SMatrix{3,3,T,9}}   # inertia about its origin
    matrix::Matrix{T}
end

function Buffers{T}(n::Integer) where {T}
    vectors() = Vector{SVector{3,T}}(undef, n)
    matrices() = Vector{SMatrix{3,3,T,9}}(undef, n)
    return Buffers{T}(matrices(), vectors(), vectors(), vectors(), vectors(), vectors(), Vector{T}(undef, n),
        Vector{T}(undef, n), vectors(), matrices(), Matrix{T}(undef, n, n))
end

function pose!(b::Buffers, arm::Arm, q)
    for (i, link) in enumerate(arm.links)
        b.turn[i] = link.rotation * hinge(link.axis, q[i])
    end
    return b
end

"""
    inverse_dynamics(arm, q, qd, qdd; gravity = true)

Joint torques needed to produce the accelerations `qdd` at angles `q` and speeds `qd`
(recursive Newton-Euler). Rotor inertia and friction are not included.

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
inverse_dynamics(arm, zeros(6), zeros(6), ones(6))
# [0.015, -0.509, -0.431, -0.111, 0.0, 0.003] N m
```
"""
function inverse_dynamics(arm::Arm, q, qd, qdd; gravity = true)
    T = promote_type(eltype(q), eltype(qd), eltype(qdd), Float64)
    return inverse_dynamics!(pose!(Buffers{T}(length(arm)), arm, q), arm, qd, qdd; gravity)
end

# the torques at the pose set by `pose!`, in `b.torque`
function inverse_dynamics!(b::Buffers{T}, arm::Arm, qd, qdd; gravity = true) where {T}
    (; turn, spin, spin_rate, origin_rate, push, twist, torque) = b
    zero3 = zero(SVector{3,T})
    lift = gravity ? -SVector{3,T}(arm.gravity) : zero3  # gravity as an upward pull on the base
    for (i, link) in enumerate(arm.links)
        from_parent = turn[i]'
        if link.parent == 0
            parent_spin, parent_spin_rate, parent_rate = zero3, zero3, lift
        else
            parent_spin, parent_spin_rate, parent_rate = spin[link.parent], spin_rate[link.parent], origin_rate[link.parent]
        end
        own = link.axis * qd[i]
        spin[i] = from_parent * parent_spin + own
        spin_rate[i] = from_parent * parent_spin_rate + link.axis * qdd[i] + cross(spin[i], own)
        origin_rate[i] = from_parent * (parent_rate + cross(parent_spin_rate, link.position) +
                                         cross(parent_spin, cross(parent_spin, link.position)))
        com_rate = origin_rate[i] + cross(spin_rate[i], link.com) + cross(spin[i], cross(spin[i], link.com))
        force = link.mass * com_rate
        push[i] = force
        twist[i] = link.inertia * spin_rate[i] + cross(spin[i], link.inertia * spin[i]) + cross(link.com, force)
    end
    for i in length(arm):-1:1
        link = arm.links[i]
        torque[i] = dot(link.axis, twist[i])
        if link.parent != 0
            carried = turn[i] * push[i]
            push[link.parent] += carried
            twist[link.parent] += turn[i] * twist[i] + cross(link.position, carried)
        end
    end
    return torque
end

"""
    bias_forces(arm, q, qd)

Torques from gravity and from the motion of the other links (Coriolis and centrifugal).

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
bias_forces(arm, zeros(6), zeros(6))
# [0.0, -0.539, -0.453, -0.117, 0.0, 0.004] N m: gravity alone, the arm at rest
```
"""
bias_forces(arm::Arm, q, qd) = inverse_dynamics(arm, q, qd, zero(q))

"""
    mass_matrix(arm, q)

Inertia seen at the joints at angles `q`, without the rotors (composite rigid body
algorithm: every link's subtree is first merged into one body, then each joint is
turned against the body it carries).

# Examples

```julia
using ActuatorID
folder = joinpath(pkgdir(ActuatorID), "validation", "data", "arm")
arm, joints = load_arm(joinpath(folder, "arm.toml"))
M = mass_matrix(arm, zeros(6))   # 6×6 Matrix{Float64}
M[1, 1]                          # 0.0153 kg m² about the base joint
```
"""
function mass_matrix(arm::Arm, q)
    T = promote_type(eltype(q), Float64)
    return mass_matrix!(pose!(Buffers{T}(length(arm)), arm, q), arm)
end

# the mass matrix at the pose set by `pose!`, in `b.matrix`
function mass_matrix!(b::Buffers{T}, arm::Arm) where {T}
    (; turn, mass, moment, inertia, matrix) = b
    links = arm.links
    for (i, link) in enumerate(links)
        mass[i] = link.mass
        moment[i] = link.mass * link.com
        inertia[i] = link.inertia + link.mass * (dot(link.com, link.com) * I - link.com * link.com')
    end
    for i in length(arm):-1:1
        parent = links[i].parent
        parent == 0 && continue
        r = links[i].position
        h = turn[i] * moment[i]
        about_child = (turn[i] * inertia[i]) * turn[i]'
        # move the reference point from the child's origin to the parent's
        inertia[parent] += about_child + (2 * dot(r, h) + mass[i] * dot(r, r)) * I -
                           (r * h' + h * r' + mass[i] * (r * r'))
        moment[parent] += h + mass[i] * r
        mass[parent] += mass[i]
    end
    fill!(matrix, zero(T))
    for j in 1:length(arm)
        # unit acceleration of joint j: torque and force on the body it carries
        torque = inertia[j] * links[j].axis
        force = cross(links[j].axis, moment[j])
        matrix[j, j] = dot(links[j].axis, torque)
        i = j
        while links[i].parent != 0
            carried = turn[i] * force
            torque = turn[i] * torque + cross(links[i].position, carried)
            force = carried
            i = links[i].parent
            matrix[i, j] = matrix[j, i] = dot(links[i].axis, torque)
        end
    end
    return matrix
end

# Solve `a * x = y` in place for a symmetric positive definite `a`: `y` becomes `x` and the
# lower half of `a` its LDL' factors. For the few joints of an arm this beats a general
# solve, and it does not allocate with derivatives either.
function solve_spd!(a, y)
    n = length(y)
    @inbounds for j in 1:n
        for k in 1:j-1, i in j:n
            a[i, j] -= a[i, k] * a[j, k] * a[k, k]
        end
        for i in j+1:n
            a[i, j] /= a[j, j]
        end
        for k in 1:j-1
            y[j] -= a[j, k] * y[k]
        end
    end
    @inbounds for j in n:-1:1
        y[j] /= a[j, j]
        for i in j+1:n
            y[j] -= a[i, j] * y[i]
        end
    end
    return y
end
