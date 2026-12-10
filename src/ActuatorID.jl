module ActuatorID

using ForwardDiff
using LinearAlgebra: I, cond, cross, diag, dot
using Logging: NullLogger, with_logger
using Optim
using OrdinaryDiffEqTsit5
using Printf
using Random
using StaticArrays
using TOML

export ServoParams, simulate
export FitResult, fit
export test_signal, synthetic_log
export load_log, save_log, report
export drift
export Arm, Link, load_arm, inverse_dynamics, bias_forces, mass_matrix

include("model.jl")
include("signals.jl")
include("fit.jl")
include("io.jl")
include("report.jl")
include("drift.jl")
include("arm.jl")

end
