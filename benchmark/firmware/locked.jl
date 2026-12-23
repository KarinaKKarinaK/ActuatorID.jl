# The locked test: both models from fits/ on every arm's test logs. Within one arm the interval is a 5 s block
# bootstrap (within-session, so optimistic); over all arms a two-stage bootstrap over the 5 recording sessions.
#   julia --project -t 5 benchmark/firmware/locked.jl [arms...]   (default: follower_day2 follower_day1 leader old)
include(joinpath(@__DIR__, "common.jl"))
arms = isempty(ARGS) ? ["follower_day2", "follower_day1", "leader", "old"] : ARGS
rng = MersenneTwister(2026)
B = 4000
rows = []
for a in arms
    f = load_fits(a)
    for x in split_of(a; parts = (:test,)).test
        l = x.log
        sq = Dict("default" => errors_of(sim_default(f.default, f.limit, l), l), "firmware" => errors_of(sim_firmware(f.firmware, f.registers, l), l))
        push!(rows, (; arm = a, x.session, sq, mask = reversal_mask(l), block = floor.(Int, l.t ./ 5)))
    end
end
blocks = []
for r in rows, k in unique(r.block)
    idx = r.block .== k
    d = Dict(m => (sum(r.sq[m][idx, :]), 6 * count(idx), sum(r.sq[m][idx, :][r.mask[idx, :]]), count(r.mask[idx, :])) for m in keys(r.sq))
    push!(blocks, (; r.arm, r.session, d))
end
agg(bs, m, rev) = rev ? 1000 * sqrt(sum(b.d[m][3] for b in bs) / sum(b.d[m][4] for b in bs)) : 1000 * sqrt(sum(b.d[m][1] for b in bs) / sum(b.d[m][2] for b in bs))
gap(bs, rev) = agg(bs, "firmware", rev) - agg(bs, "default", rev)
function interval(bs; rev = false)
    boot = [gap(rand(rng, bs, length(bs)), rev) for _ in 1:B]
    return gap(bs, rev), quantile(boot, 0.025), quantile(boot, 0.975)
end
println("| Arm | Test logs | Default | Firmware | Firmware minus default | At reversals: default / firmware, difference |\n|---|---|---|---|---|---|")
for a in arms
    bs = filter(b -> b.arm == a, blocks)
    d, lo, hi = interval(bs)
    dr, lor, hir = interval(bs; rev = true)
    @printf("| %s | %d | %.2f | %.2f | %+.2f [%+.2f, %+.2f] | %.2f / %.2f, %+.2f [%+.2f, %+.2f] |\n", a, count(r -> r.arm == a, rows),
        agg(bs, "default", false), agg(bs, "firmware", false), d, lo, hi, agg(bs, "default", true), agg(bs, "firmware", true), dr, lor, hir)
end
sessions = unique(b.session for b in blocks)
for rev in (false, true)
    point = mean(gap(filter(b -> b.session == s, blocks), rev) for s in sessions)
    boot = map(1:B) do _
        mean(begin
            bs = filter(b -> b.session == s, blocks)
            gap(rand(rng, bs, length(bs)), rev)
        end for s in rand(rng, sessions, length(sessions)))
    end
    @printf("all %d sessions, firmware minus default%s: %+.2f mrad [%+.2f, %+.2f]\n", length(sessions), rev ? " at reversals" : "", point,
        quantile(boot, 0.025), quantile(boot, 0.975))
end
