"""
    drift(before, after; ratio = 1.25, sigmas = 3)

Compare two fits of the same joint, for example one from when the arm was new and
one from today. Returns the parameters that moved by more than the factor `ratio`
and by more than `sigmas` combined standard errors, as `name => (before, after)`.
A joint whose friction or delay has drifted is a joint worth looking at.
"""
function drift(before::FitResult, after::FitResult; ratio = 1.25, sigmas = 3)
    changed = Pair{Symbol,Tuple{Float64,Float64}}[]
    for name in before.free
        name in after.free || continue
        old, new = getfield(before.params, name), getfield(after.params, name)
        spread = hypot(getfield(before.stderr, name), getfield(after.stderr, name))
        isfinite(spread) || continue
        moved = max(abs(old), abs(new)) > ratio * min(abs(old), abs(new))
        if moved && abs(new - old) > sigmas * spread
            push!(changed, name => (old, new))
        end
    end
    return changed
end
