module ActuatorID

using ForwardDiff
using LinearAlgebra: Diagonal, I, LAPACKException, SingularException, cond, cross, diag, dot, eigen, logdet, Symmetric
using PrecompileTools: @compile_workload, @setup_workload
using Printf
using Random
using StaticArrays
using TOML

export ServoParams, simulate
export FitResult, fit, time_constant
export test_signal, synthetic_log
export information, design_signal
export load_log, save_log, report, explore, explore_live
export drift
export FrictionNet, LearnedFit, fit_friction, friction
export Arm, Link, load_arm, with_payload, inverse_dynamics, bias_forces, mass_matrix, firmware_ramp, fit_acceleration
export JointServo, simulate_arm, load_log_matrix
export ArmFitResult, fit_arm, fit_payload, first_guess, gravity_amplitude
export compensate
export mujoco_xml, urdf_xml, save_servos, load_servos
export FirmwareRegisters, FirmwareServo, FirmwareFitResult, simulate_firmware, fit_firmware, save_firmware, load_firmware, load_registers

include("optimize.jl")
include("tsit5.jl")
include("model.jl")
include("signals.jl")
include("fit.jl")
include("io.jl")
include("report.jl")
include("explore.jl")
include("drift.jl")
include("design.jl")
include("learned.jl")
include("arm.jl")
include("arm_fit.jl")
include("compensate.jl")
include("export.jl")
include("firmware.jl")
include("precompile.jl")

end
