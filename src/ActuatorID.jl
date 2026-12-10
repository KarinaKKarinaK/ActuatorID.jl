module ActuatorID

using ForwardDiff
using LinearAlgebra: diag, pinv
using Logging: NullLogger, with_logger
using Optim
using OrdinaryDiffEqTsit5
using Random

export ServoParams, simulate
export FitResult, fit
export test_signal, synthetic_log

include("model.jl")
include("signals.jl")
include("fit.jl")

end
