# Register-change runs of 2026-12-15 (hardware/logs_2026_12_15/follower_registers): P halved, D doubled, dead
# zone 3, mid pose, 15 s, no refit. The firmware model is given the new registers ("stock": told the old ones);
# the default model cannot represent them and keeps its fitted gains. One run per setting.
#   julia --project -t 5 benchmark/firmware/registers.jl [arms...]   (default: follower_day2 follower_day1 old)
include(joinpath(@__DIR__, "common.jl"))
arms = isempty(ARGS) ? ["follower_day2", "follower_day1", "old"] : ARGS
stock = FirmwareRegisters()
settings = [("p_half", FirmwareRegisters(; P = stock.P .÷ 2)), ("d_double", FirmwareRegisters(; D = stock.D .* 2)),
    ("deadzone_3", FirmwareRegisters(; dead_cw = 3, dead_ccw = 3))]
println("mrad RMS, all joints | at reversals\n\n| Fit from | Setting | Default | Firmware | Firmware, stock registers |\n|---|---|---|---|---|")
for a in arms
    f = load_fits(a)
    for (tag, registers) in settings
        l = read_log(joinpath(HW, "logs_2026_12_15", "follower_registers", "follower_$tag.csv"); offset = pose_offset("mid"))
        m = reversal_mask(l)
        score(sim) = (sq = errors_of(sim, l); @sprintf("%.2f / %.2f", rms(sq), rms(sq[m])))
        println("| $a | $tag | ", score(sim_default(f.default, f.limit, l)), " | ", score(sim_firmware(f.firmware, registers, l)), " | ",
            score(sim_firmware(f.firmware, stock, l)), " |")
    end
end
