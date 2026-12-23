@testset "firmware model" begin
    root = joinpath(@__DIR__, "..")
    arm, _ = load_arm(joinpath(root, "python", "actuatorid", "so101.toml"))
    names, start = load_servos(joinpath(root, "python", "actuatorid", "so101_start.toml"))
    servos = FirmwareServo.(start)
    counts = 4096 / 2pi
    # the drive the loop puts out on the first tick, for a goal `offset` counts from the start, not ramped
    function first_duty(offset; registers = FirmwareRegisters())
        t = collect(0.0:0.005:0.02)
        commands = repeat(fill(offset / counts, 6)', length(t))
        duty = zeros(length(t), 6)
        simulate_firmware(arm, servos, t, commands; registers, angles0 = zeros(6), ramp = false, duty)
        return duty[1, :]
    end

    @testset "registers on file" begin
        r = FirmwareRegisters()
        @test r.P == [16, 32, 32, 16, 16, 16] && r.D == fill(32, 6) && r.bias == fill(16, 6)
        @test r.torque_limit == [1000, 1000, 1000, 1000, 1000, 500] && r.d_period == 10
        @test_throws ArgumentError FirmwareRegisters(; I = 1)
        @test_throws ArgumentError FirmwareRegisters(; D = [32, 32])
    end

    @testset "whole counts and the dead zone" begin
        @test all(iszero, first_duty(1.0))                                   # inside the dead zone of 1 count
        @test all(iszero, first_duty(0.4; registers = FirmwareRegisters(; dead_cw = 0, dead_ccw = 0)))   # rounds to 0 counts
        # one count outside a zero dead zone: P * 1 / 4 plus the start-force bias of 16, in 0.1 %
        @test first_duty(1.0; registers = FirmwareRegisters(; dead_cw = 0, dead_ccw = 0)) ≈ ([16, 32, 32, 16, 16, 16] ./ 4 .+ 16) ./ 1000
        @test first_duty(3.0) ≈ ([16, 32, 32, 16, 16, 16] .* 2 ./ 4 .+ 16) ./ 1000     # 3 counts minus a dead zone of 1
        @test first_duty(-3.0) ≈ -first_duty(3.0)
    end

    @testset "the torque limit register clamps the drive" begin
        @test first_duty(600.0) ≈ [1, 1, 1, 1, 1, 0.5]
        @test first_duty(600.0; registers = FirmwareRegisters(; torque_limit = 300)) ≈ fill(0.3, 6)
    end

    log = load_log_matrix(joinpath(root, "hardware", "logs_record", "follower_day2_mid_steps.csv"), names)
    w = 1:findfirst(>=(2.0), log.t)
    t, commands, angles = log.t[w], log.commands[w, :], log.angles[w, :]

    @testset "D refreshed every d_period ticks changes the motion" begin
        a = simulate_firmware(arm, servos, t, commands; angles0 = angles[1, :])
        b = simulate_firmware(arm, servos, t, commands; angles0 = angles[1, :], registers = FirmwareRegisters(; d_period = 1))
        @test size(a) == size(angles) && all(isfinite, a)
        @test maximum(abs.(a .- b)) > 1e-4
    end

    @testset "gradient through the rounding agrees with finite differences" begin
        target = simulate_firmware(arm, servos, t, commands; angles0 = angles[1, :])
        loss(tau) = sum(abs2, simulate_firmware(arm, [FirmwareServo(s; tau) for s in servos], t, commands; angles0 = angles[1, :]) .- target)
        g = ActuatorID.ForwardDiff.derivative(loss, 3.6)
        h = 0.1
        fd = (loss(3.6 + h) - loss(3.6 - h)) / 2h
        @test g > 0 && isapprox(g, fd; rtol = 0.15)
    end

    @testset "a fit finds the motor's torque from a simulated log" begin
        truth = [FirmwareServo(s; tau = 2.5) for s in servos]
        simulated = simulate_firmware(arm, truth, t, commands; angles0 = angles[1, :])
        r = fit_firmware(arm, [(; t, commands, angles = simulated)]; start = servos, iterations = 8)
        @test all(r.rmse .< 2e-3)
        @test all(abs.(getfield.(r.servos, :tau) .- 2.5) .< 0.5)
    end

    @testset "values file round trip, and no export" begin
        mktempdir() do folder
            registers = FirmwareRegisters(; P = [8, 16, 16, 8, 8, 8], dead_cw = 3, acceleration = [39.0, 39.0, Inf, 39.0, 39.0, 39.0])
            path = save_firmware(joinpath(folder, "fw.toml"), names, servos, registers)
            back_names, back, back_registers = load_firmware(path)
            @test back_names == names
            @test all(isapprox(getfield(a, f), getfield(b, f); rtol = 1e-9) for (a, b) in zip(back, servos) for f in fieldnames(FirmwareServo))
            @test all(getfield(back_registers, f) == getfield(registers, f) for f in fieldnames(FirmwareRegisters))
            @test_throws ArgumentError load_servos(path)
            @test_throws ArgumentError mujoco_xml(names, servos)
            @test_throws ArgumentError urdf_xml(names, servos)
            write(joinpath(folder, "regs.toml"), "P = [8, 16, 16, 8, 8, 8]\n")
            @test load_registers(joinpath(folder, "regs.toml")).P == [8, 16, 16, 8, 8, 8]
            @test load_registers(joinpath(folder, "regs.toml")).D == FirmwareRegisters().D
            @test_throws ArgumentError load_firmware(joinpath(root, "python", "actuatorid", "so101_start.toml"))
        end
    end
end
