module TestConstraintSumDistancesBridge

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
    MOI.Bridges.runtests(
        MathOptVRP.Bridges.Constraint.SumDistancesBridge,
        model -> begin
            x = MOI.add_variables(model, 4)
            MOI.add_constraint(model, _nonlinear(x), MOI.LessThan(10.0))
        end,
        model -> begin
            x = MOI.add_variables(model, 4)
            t = MOI.add_variables(model, 2)
            _add_sum_distances(model, x, t)
            f = 1.0 * t[1] + 2.0 * t[2] + 1.0 * x[1]
            MOI.add_constraint(model, f, MOI.LessThan(9.0))
        end,
    )
    return
end

# A path through less than two nodes has length zero, and the difference of
# two paths, or a path times constants, is affine.
function test_runtests_difference()
    MOI.Bridges.runtests(
        MathOptVRP.Bridges.Constraint.SumDistancesBridge,
        model -> begin
            x = MOI.add_variables(model, 3)
            f = MOI.ScalarNonlinearFunction(
                :-,
                Any[
                    MOI.ScalarNonlinearFunction(
                        :*,
                        Any[2.0, _sum_distances(MOI.VectorOfVariables(x[1:2])), 3.0],
                    ),
                    _sum_distances(MOI.VectorOfVariables(x[3:3])),
                ],
            )
            MOI.add_constraint(model, f, MOI.EqualTo(0.0))
        end,
        model -> begin
            x = MOI.add_variables(model, 3)
            t = MOI.add_variable(model)
            MOI.add_constraint(
                model,
                MOI.VectorAffineFunction{Float64}(MOI.VectorOfVariables([t; x[1:2]])),
                MathOptVRP.SumDistances(Float64.(DISTANCE), 0),
            )
            MOI.add_constraint(model, 6.0 * t, MOI.EqualTo(0.0))
        end,
    )
    return
end

function test_not_affine()
    model = MOI.Utilities.Model{Float64}()
    x = MOI.add_variables(model, 2)
    for f in _not_affine(x)
        @test_throws MOI.UnsupportedConstraint MOI.Bridges.Constraint.bridge_constraint(
            MathOptVRP.Bridges.Constraint.SumDistancesBridge{Float64,MOI.LessThan{Float64}},
            model,
            f,
            MOI.LessThan(1.0),
        )
    end
    # Nothing was added to the model before the error.
    @test MOI.get(model, MOI.NumberOfVariables()) == 2
    return
end

end # module TestConstraintSumDistancesBridge

TestConstraintSumDistancesBridge.runtests()
