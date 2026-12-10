module ActuatorID

using ForwardDiff
using LinearAlgebra: cond, diag
using Logging: NullLogger, with_logger
using Optim
using OrdinaryDiffEqTsit5
using Printf
using Random

export ServoParams, simulate
export FitResult, fit
export test_signal, synthetic_log
export load_log, save_log, report
export drift

include("model.jl")
include("signals.jl")
include("fit.jl")
include("io.jl")
include("report.jl")
include("drift.jl")

end
