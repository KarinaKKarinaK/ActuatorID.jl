using ActuatorID
using Test

@testset "ActuatorID" begin
    include("model.jl")
    include("fit.jl")
    include("io.jl")
end
