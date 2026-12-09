module TestObjectiveSumDistancesBridge

using Test

import MathOptInterface as MOI
import MathOptVRP

include(joinpath(@__DIR__, "../utilities.jl"))

function runtests()
    for name in names(@__MODULE__; all = true)
        if startswith("$(name)", "test_")
            @testset "$(name)" begin
                getfield(@__MODULE__, name)()
            end
        end
    end
    return
end

function test_runtests()
    for sense in (MOI.MIN_SENSE, MOI.MAX_SENSE)
        MOI.Bridges.runtests(
            MathOptVRP.Bridges.Objective.SumDistancesBridge,
            model -> begin
                x = MOI.add_variables(model, 4)
                MOI.set(model, MOI.ObjectiveSense(), sense)
                f = _nonlinear(x)
                MOI.set(model, MOI.ObjectiveFunction{typeof(f)}(), f)
            end,
            model -> begin
                x = MOI.add_variables(model, 4)
                t = MOI.add_variables(model, 2)
                _add_sum_distances(model, x, t)
                MOI.set(model, MOI.ObjectiveSense(), sense)
                f = 1.0 * t[1] + 2.0 * t[2] + 1.0 * x[1] + 1.0
                MOI.set(model, MOI.ObjectiveFunction{typeof(f)}(), f)
            end,
        )
    end
    return
end

function test_not_affine()
    model = MOI.Utilities.Model{Float64}()
    x = MOI.add_variables(model, 2)
    for f in _not_affine(x)
        @test_throws MOI.UnsupportedAttribute MOI.Bridges.Objective.bridge_objective(
            MathOptVRP.Bridges.Objective.SumDistancesBridge{Float64},
            model,
            f,
        )
    end
    # Nothing was added to the model before the error.
    @test MOI.get(model, MOI.NumberOfVariables()) == 2
    return
end

end # module TestObjectiveSumDistancesBridge

TestObjectiveSumDistancesBridge.runtests()
