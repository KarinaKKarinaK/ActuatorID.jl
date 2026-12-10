@testset "logs and reports" begin
    truth = ServoParams(; k = 180.0, b = 14.0, delay = 0.02)
    log = synthetic_log(truth; noise = 0.001, rng = StableRNG(8), duration = 3.0)

    mktempdir() do folder
        @testset "CSV round trip" begin
            path = save_log(joinpath(folder, "joint.csv"), log)
            back = load_log(path)
            @test back.t == log.t && back.command == log.command && back.angle == log.angle
        end

        @testset "extra columns and column order do not matter" begin
            path = joinpath(folder, "extra.csv")
            write(path, "angle, load ,command,t\n0.1,5,0.2,0.0\n0.15,6,0.2,0.01\n")
            back = load_log(path)
            @test back.t == [0.0, 0.01] && back.command == [0.2, 0.2] && back.angle == [0.1, 0.15]
        end

        @testset "bad files are rejected" begin
            path = joinpath(folder, "bad.csv")
            write(path, "t,angle\n0,0\n")
            @test_throws ArgumentError load_log(path)
            write(path, "t,command,angle\n")
            @test_throws ArgumentError load_log(path)
        end

        @testset "interactive page" begin
            result = fit(log.t, log.command, log.angle; free = (:k, :b, :delay))
            page = read(explore(joinpath(folder, "explore.html"), log, result; title = "wrist"), String)
            # one slider per parameter, starting at the fitted value, and the log itself
            @test count("<input type=\"range\"", page) == length(ActuatorID.EXPLORE_NAMES)
            @test occursin("id=\"s_k\"", page) && occursin("data-fit=\"$(result.params.k)\"", page)
            @test occursin("const t = [0,0.01,", page)
            @test occursin("function simulate(p)", page)
            # a torque limit that was not fitted is infinite; the slider gets a large finite value
            @test occursin("id=\"s_limit\"", page) && !occursin("data-fit=\"Inf\"", page)
        end

        @testset "report and printed summary" begin
            result = fit(log.t, log.command, log.angle; free = (:k, :b, :delay))
            page = read(report(joinpath(folder, "report.html"), log, result; title = "wrist"), String)
            @test occursin("<svg", page) && occursin("wrist", page)
            @test occursin("<code>k</code>", page) && !occursin("<code>limit</code>", page)
            text = sprint(show, MIME"text/plain"(), result)
            @test occursin("rmse", text) && occursin("delay", text) && !occursin("limit", text)
        end
    end
end
