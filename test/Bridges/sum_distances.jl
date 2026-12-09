module TestSumDistancesBridges

using Test

import MathOptInterface as MOI
import MathOptVRP

include(joinpath(@__DIR__, "utilities.jl"))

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

# A backend supporting `SumDistances` but not `:sum_distances` gets the
# objective from `Objective.SumDistancesBridge` rather than with a slack
# variable and `Constraint.SumDistancesBridge`, which it gets for the
# constraints.
function test_add_all_bridges()
    model = MOI.Bridges.full_bridge_optimizer(SumDistancesModel{Float64}(), Float64)
    MathOptVRP.Bridges.add_all_bridges(model)
    x = MOI.add_variables(model, 4)
    f = _nonlinear(x)
    MOI.set(model, MOI.ObjectiveSense(), MOI.MIN_SENSE)
    MOI.set(model, MOI.ObjectiveFunction{MOI.ScalarNonlinearFunction}(), f)
    @test MOI.Bridges.bridge_type(model, MOI.ScalarNonlinearFunction) ==
          MathOptVRP.Bridges.Objective.SumDistancesBridge{Float64}
    c = MOI.add_constraint(model, f, MOI.LessThan(10.0))
    S = MOI.LessThan{Float64}
    @test MOI.Bridges.bridge_type(model, MOI.ScalarNonlinearFunction, S) ==
          MathOptVRP.Bridges.Constraint.SumDistancesBridge{Float64,S}
    @test MOI.get(model.model, MOI.NumberOfVariables()) == 4 + 2 + 2
    F = MOI.VectorAffineFunction{Float64}
    S = MathOptVRP.SumDistances{Float64}
    @test MOI.get(model.model, MOI.NumberOfConstraints{F,S}()) == 4
    @test MOI.get(model, MOI.ConstraintSet(), c) == MOI.LessThan(10.0)
    return
end

# The objective value and the constraint primal are those of the affine
# functions, as the variables of the `SumDistances` constraints have the value
# of the `:sum_distances` subexpressions that they replace.
function test_results()
    mock = MOI.Utilities.MockOptimizer(SumDistancesModel{Float64}())
    model = MOI.Bridges.full_bridge_optimizer(mock, Float64)
    MathOptVRP.Bridges.add_all_bridges(model)
    x = MOI.add_variables(model, 4)
    f = _nonlinear(x)
    MOI.set(model, MOI.ObjectiveSense(), MOI.MIN_SENSE)
    MOI.set(model, MOI.ObjectiveFunction{MOI.ScalarNonlinearFunction}(), f)
    c = MOI.add_constraint(model, f, MOI.LessThan(30.0))
    # The objective is affine for both senses so it stays bridged.
    MOI.set(model, MOI.ObjectiveSense(), MOI.MAX_SENSE)
    @test MOI.get(mock, MOI.ObjectiveSense()) == MOI.MAX_SENSE
    @test MOI.get(mock, MOI.ObjectiveFunctionType()) == MOI.ScalarAffineFunction{Float64}
    # `x[1:4] == [1, 2, 0, 1]`, so the routes are `[3, 1, 2, 3]` and `[1]`. The
    # first two variables `t` are for the objective and the last two for the
    # constraint.
    values = [1.0, 2.0, 0.0, 1.0, 5 + 1 + 3, 0.0, 5 + 1 + 3, 0.0]
    MOI.Utilities.set_mock_optimize!(
        mock,
        mock -> MOI.Utilities.mock_optimize!(mock, values),
    )
    MOI.optimize!(model)
    @test MOI.get(model, MOI.ObjectiveValue()) == 9 + 1 + 1
    @test MOI.get(model, MOI.ConstraintPrimal(), c) == 9 + 1 + 1
    return
end

end # module TestSumDistancesBridges

TestSumDistancesBridges.runtests()
