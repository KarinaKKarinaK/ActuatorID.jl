using ActuatorID
using Test

@testset "ActuatorID" begin
    include("model.jl")
    include("fit.jl")
    include("io.jl")
    include("drift.jl")
    include("gear.jl")
    include("design.jl")
    include("learned.jl")
    include("so101.jl")
    include("arm.jl")
    include("arm_fit.jl")
    include("multi.jl")
    include("firmware.jl")
    include("compensate.jl")
end
