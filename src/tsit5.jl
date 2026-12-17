# Tsitouras 5(4) Runge-Kutta method with error control and dense output (Tsitouras 2011,
# "Runge-Kutta pairs of order 5(4) satisfying only the first column simplifying assumption").
# The tableau, the error norm, the first step and the PI step-size control follow the defaults
# of Tsit5 in OrdinaryDiffEq.jl, so a solve takes the same steps.
#
# `f(x, p, t)` returns the derivative when the state is an SVector; with a Vector state it is
# `f(dx, x, p, t)` and writes it into dx. States can hold ForwardDiff duals: the error norm
# includes their partials, as in OrdinaryDiffEq, so derivatives are kept to the tolerance too.

struct ODEProblem{F,U,P}
    f::F
    u0::U
    tspan::Tuple{Float64,Float64}
    p::P
end

const TSIT5_C = (0.161, 0.327, 0.9, 0.9800255409045097)
const TSIT5_A = ((0.161,),
                 (-0.008480655492356989, 0.335480655492357),
                 (2.8971530571054935, -6.359448489975075, 4.3622954328695815),
                 (5.325864828439257, -11.748883564062828, 7.4955393428898365, -0.09249506636175525),
                 (5.86145544294642, -12.92096931784711, 8.159367898576159, -0.071584973281401, -0.028269050394068383),
                 (0.09646076681806523, 0.01, 0.4798896504144996, 1.379008574103742, -3.290069515436081, 2.324710524099774))
# fifth-order solution minus the embedded fourth-order one
const TSIT5_BTILDE = (-0.0017800110522257714, -0.0008164344596567469, 0.007880878010261995, -0.1447110071732629,
                      0.5823571654525552, -0.45808210592918697, 0.015151515151515152)
# dense output: weight 1 at the fraction θ of a step is θ * evalpoly(θ, TSIT5_R[1]), the
# others θ^2 * evalpoly(θ, TSIT5_R[i])
const TSIT5_R = ((1.0, -2.763706197274826, 2.9132554618219126, -1.0530884977290216),
                 (0.13169999999999998, -0.2234, 0.1017),
                 (3.9302962368947516, -5.941033872131505, 2.490627285651253),
                 (-12.411077166933676, 30.33818863028232, -16.548102889244902),
                 (37.50931341651104, -88.1789048947664, 47.37952196281928),
                 (-27.896526289197286, 65.09189467479366, -34.87065786149661),
                 (1.5, -4.0, 2.5))

# step-size control: PI gains 0.7/5 and 0.4/5, safety 0.9, steps shrink at most 5 times and grow
# at most 10 times (10^4 times after the first step, as in OrdinaryDiffEq)
const TSIT5_BETA1, TSIT5_BETA2, TSIT5_GAMMA = 0.14, 0.08, 0.9
const TSIT5_QMIN, TSIT5_QMAX, TSIT5_QMAX_FIRST, TSIT5_ERROLD_MIN = 0.2, 10.0, 1e4, 1e-4
const TSIT5_MAXITERS = 10^6

# x^y to a few digits through a Float32 logarithm, as OrdinaryDiffEq computes the step-size
# factors (FastPower.jl, after Goldberg's fast approximate logarithms); x >= 0
function fastpower(x::Float64, y::Float64)
    iszero(x) && return 0.0
    isinf(x) && isinf(y) && return Inf
    return Float64(@fastmath exp2(Float32(y) * fastlog2(Float32(x))))
end
function fastlog2(x::Float32)
    bits = reinterpret(UInt32, x)
    biased = (bits >> 23) & 0xff
    upper = !iszero(bits & 0x00400000)
    twice = if 0 < biased < 0xff
        abs(x) * ldexp(1.0f0, Int32(128) - Int32(biased))
    else
        fraction = Float32(bits & 0x007fffff) * (2 * eps(Float32))
        scaled = abs(x) * ldexp(1.0f0, 127)
        iszero(biased) ? 2.0f0 + ifelse(iszero(scaled), fraction, scaled) : 2.0f0 + fraction
    end
    significand = twice * ifelse(upper, 0.25f0, 0.5f0)
    exponent = Int32(biased) - Int32(127) + upper
    quotient = muladd(significand, 0.338953f0, 1.8596461f0) / (significand + 0.523692f0)
    return muladd(significand - 1.0f0, quotient, exponent)
end

# sum of squares and number of entries, counting the partials of duals
squares(x::Real) = abs2(x)
squares(x::ForwardDiff.Dual) = squares(ForwardDiff.value(x)) + sum(squares, ForwardDiff.partials(x))
entries(::Real) = 1
entries(x::ForwardDiff.Dual) = entries(ForwardDiff.value(x)) + sum(entries, ForwardDiff.partials(x))
magnitude(x::Real) = abs(x)
magnitude(x::ForwardDiff.Dual) = sqrt(squares(x))
# root mean square of g(i) over the entries of x. A Float64 Vector state passes a buffer of
# its size: the values are stored and summed with @fastmath, as OrdinaryDiffEq sums them.
function rms_norm(g, x, buffer::Vector{Float64})
    @inbounds for i in eachindex(buffer)
        buffer[i] = g(i)
    end
    s = 0.0
    @inbounds @fastmath for y in buffer
        s += abs2(y)
    end
    return Base.FastMath.sqrt_fast(s / max(length(buffer), 1))
end
function rms_norm(g, x, ::Nothing)
    s, n = 0.0, 0
    @inbounds for i in eachindex(x)
        y = g(i)
        s += squares(y)
        n += entries(y)
    end
    return sqrt(s / n)
end

# u + dt * sum(a[i] * k[i]), written into `out` when the state is a Vector. The sums use
# muladd in the order OrdinaryDiffEq does, so both round alike.
@inline function weighted_sum(a::NTuple{N}, k) where {N}
    s = a[1] * k[1]
    for i in 2:N
        s = muladd(a[i], k[i], s)
    end
    return s
end
@inline entry(k, j) = map(x -> @inbounds(x[j]), k)
@inline combine!(::SVector, u, dt, a::Tuple{Real}, k) = muladd(dt * a[1], k[1], u)
@inline combine!(::SVector, u, dt, a::Tuple, k) = muladd(dt, weighted_sum(a, k), u)
@inline function combine!(out::Vector, u, dt, a::Tuple, k)
    @inbounds for j in eachindex(out)
        out[j] = length(a) == 1 ? muladd(dt * a[1], k[1][j], u[j]) : muladd(dt, weighted_sum(a, entry(k, j)), u[j])
    end
    return out
end
@inline derivative!(f, ::SVector, x, p, t) = f(x, p, t)
@inline derivative!(f, out::Vector, x, p, t) = (f(out, x, p, t); out)

# first step size (Hairer, Norsett and Wanner, Solving ODEs I, II.4), as OrdinaryDiffEq chooses it
function initial_step(f, u0, f0, p, t0, dtmax, tol, scratch, buffer)
    dtmin = nextfloat(eps(t0))
    smalldt = max(dtmin, 1e-6)
    scale(i) = muladd(magnitude(u0[i]), tol, tol)
    d0 = rms_norm(i -> u0[i] / scale(i), u0, buffer)
    d1 = rms_norm(i -> f0[i] / scale(i), u0, buffer)
    isnan(d1) && return NaN
    dt0 = d0 < 1e-5 || d1 < 1e-5 ? smalldt : d0 / d1 / 100
    dt0 = min(dt0, dtmax)
    u1 = combine!(scratch[1], u0, dt0, (1.0,), (f0,))
    f1 = derivative!(f, scratch[2], u1, p, t0 + dt0)
    f1 == f0 && return max(dtmin, 100dt0)
    d2 = rms_norm(i -> (f1[i] - f0[i]) / scale(i), u0, buffer) / dt0
    m = max(d1, d2)
    dt1 = m <= 1e-15 ? max(smalldt, dt0 * 1e-3) : 10^(-(2 + log10(m)) / 5)
    return max(dtmin, min(100dt0, dt1, dtmax))
end

# scaled error estimate of a step: below 1 the step is accepted
function step_error(uprev, u, k, dt, tol, buffer)
    return rms_norm(u, buffer) do i
        dt * weighted_sum(TSIT5_BTILDE, entry(k, i)) / muladd(max(magnitude(uprev[i]), magnitude(u[i])), tol, tol)
    end
end

# the state at the fraction θ of the step from uprev
function interpolate(uprev, k, dt, θ)
    θ2 = θ * θ
    weights = ntuple(i -> i == 1 ? θ * evalpoly(θ, TSIT5_R[1]) : θ2 * evalpoly(θ, TSIT5_R[i]), Val(7))
    return combine!(copy(uprev), uprev, dt, weights, k)
end

"""
    tsit5(problem, saveat, tol)

States at the times `saveat` (sorted, starting at the start of `problem.tspan` and ending at its
end), with absolute and relative tolerance `tol`. Returns `nothing` if the solve fails: a state
that is not finite, a step size that shrinks to nothing or is NaN, or too many steps.
"""
function tsit5(problem::ODEProblem, saveat, tol)
    (; f, u0, p) = problem
    t0, tend = problem.tspan
    saved = Vector{typeof(u0)}(undef, length(saveat))
    saved[1] = copy(u0)
    length(saveat) == 1 && return saved
    dtmax = tend - t0
    # buffers for a Vector state; with an SVector these are just starting values
    uprev, u, tmp = copy(u0), copy(u0), copy(u0)
    k1, k2, k3, k4, k5, k6, k7 = (zero(u0) for _ in 1:7)
    k1 = derivative!(f, k1, uprev, p, t0)
    buffer = u0 isa Vector{Float64} ? similar(u0) : nothing
    dt = initial_step(f, u0, k1, p, t0, dtmax, tol, (tmp, k2), buffer)
    isnan(dt) && return nothing
    t, next, accepted, errold, q11 = t0, 2, 0, TSIT5_ERROLD_MIN, 1.0
    a2, a3, a4, a5, a6, a7 = TSIT5_A
    c1, c2, c3, c4 = TSIT5_C
    for iteration in 1:TSIT5_MAXITERS+1
        iteration > TSIT5_MAXITERS && return nothing
        dt = max(min(dt, dtmax), eps(t))
        # the last step ends on tend exactly
        distance = tend - t
        last = dt + 100eps(max(abs(t), abs(tend))) >= distance
        dt = min(dt, distance)
        isnan(dt) && return nothing

        tmp = combine!(tmp, uprev, dt, a2, (k1,))
        k2 = derivative!(f, k2, tmp, p, muladd(c1, dt, t))
        tmp = combine!(tmp, uprev, dt, a3, (k1, k2))
        k3 = derivative!(f, k3, tmp, p, muladd(c2, dt, t))
        tmp = combine!(tmp, uprev, dt, a4, (k1, k2, k3))
        k4 = derivative!(f, k4, tmp, p, muladd(c3, dt, t))
        tmp = combine!(tmp, uprev, dt, a5, (k1, k2, k3, k4))
        k5 = derivative!(f, k5, tmp, p, muladd(c4, dt, t))
        tmp = combine!(tmp, uprev, dt, a6, (k1, k2, k3, k4, k5))
        k6 = derivative!(f, k6, tmp, p, t + dt)
        u = combine!(u, uprev, dt, a7, (k1, k2, k3, k4, k5, k6))
        k7 = derivative!(f, k7, u, p, t + dt)
        err = step_error(uprev, u, (k1, k2, k3, k4, k5, k6, k7), dt, tol, buffer)
        isnan(err) && return nothing

        qmax = accepted == 0 ? TSIT5_QMAX_FIRST : TSIT5_QMAX
        if iszero(err)
            q = inv(qmax)
        else
            q11 = fastpower(err, TSIT5_BETA1)
            # q11 / errold^beta2 / gamma, grouped as OrdinaryDiffEq's compiled code rounds it
            q = clamp(q11 / (fastpower(errold, TSIT5_BETA2) * TSIT5_GAMMA), inv(qmax), inv(TSIT5_QMIN))
        end
        if err <= 1
            all(isfinite, u) || return nothing
            tnew = last ? tend : t + dt
            while next <= length(saveat) && saveat[next] <= tnew
                saved[next] = saveat[next] == tnew ? copy(u) :
                    interpolate(uprev, (k1, k2, k3, k4, k5, k6, k7), dt, (saveat[next] - t) / dt)
                next += 1
            end
            last && return next > length(saveat) ? saved : nothing
            dtnew = q == 1 ? dt : dt / q
            errold = max(err, TSIT5_ERROLD_MIN)
            dtnew = (tnew + dtnew) - tnew
            dt = max(min(dtnew, dtmax), eps(tnew))
            t = tnew
            accepted += 1
            uprev, u = u, uprev
            k1, k7 = k7, k1
        else
            dt /= min(inv(TSIT5_QMIN), q11 / TSIT5_GAMMA)
            dt <= eps(t) && return nothing
        end
    end
end
