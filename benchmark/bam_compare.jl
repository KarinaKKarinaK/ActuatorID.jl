# Fit the pendulum test rig logs of the BAM comparison with ActuatorID.jl and score
# the fit on the validation logs.
#
#   julia --project benchmark/bam_compare.jl benchmark/bam_data
#
# The argument is the folder written by `benchmark/bam_logs.py record` (see that file
# for the whole procedure). The logs in csv/train are fitted together, then the
# fitted model predicts the logs in csv/validation, which the fit never saw. Each
# prediction starts from the first angle of the log, at rest.
#
# The fit runs twice and both times are printed. The first includes compilation,
# the second is the one to compare with other tools.

using ActuatorID
using Printf

function load_folder(folder)
    files = sort(filter(endswith(".csv"), readdir(folder)))
    return [first(splitext(file)) => load_log(joinpath(folder, file)) for file in files]
end

function main(args)
    isempty(args) && return println("usage: julia --project benchmark/bam_compare.jl data_folder")
    train = load_folder(joinpath(args[1], "csv", "train"))
    validation = load_folder(joinpath(args[1], "csv", "validation"))
    logs = last.(train)
    println("training logs: ", join(first.(train), ", "))
    println("threads: ", Threads.nthreads(), ", starting points: ", length(ActuatorID.default_starts()),
        ", at most 100 Levenberg-Marquardt iterations each")

    first_time = @elapsed fit(logs; gravity = true, hold = true)
    second_time = @elapsed result = fit(logs; gravity = true, hold = true)
    @printf("fit time: first run %.2f s (with compilation), second run %.2f s\n", first_time, second_time)
    show(stdout, MIME"text/plain"(), result)
    println()

    println("validation logs, error of the predicted angle:")
    for (name, log) in validation
        predicted = simulate(result.params, log.t, log.command; angle0 = log.angle[1], hold = true)
        predicted === nothing && (println(name, ": the simulation failed"); continue)
        errors = predicted .- log.angle
        mae = 1e3 * sum(abs, errors) / length(errors)
        rms = 1e3 * sqrt(sum(abs2, errors) / length(errors))
        @printf("%-16s MAE %7.3f mrad   RMS %7.3f mrad   %d samples\n", name, mae, rms, length(errors))
    end
end

main(ARGS)
