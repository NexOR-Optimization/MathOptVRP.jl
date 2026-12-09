# Shared by the tests of the bridges of `:sum_distances`.

const DISTANCE = [0 1 2; 4 0 3; 5 6 0]

function _sum_distances(nodes)
    return MOI.ScalarNonlinearFunction(:sum_distances, Any[DISTANCE, nodes])
end

# The function that JuMP gives for
#
#     op_sum_distances(DISTANCE, [3; x[1]; x[2]; 3]) +
#     2 * op_sum_distances(DISTANCE, x[3:4]) + x[1] + 1
#
# with a `MOI.VectorAffineFunction` for the first nodes and a
# `MOI.VectorOfVariables` for the second ones.
function _nonlinear(x)
    route = MOI.Utilities.operate(vcat, Float64, 3.0, x[1], x[2], 3.0)
    return MOI.ScalarNonlinearFunction(
        :+,
        Any[
            _sum_distances(route),
            MOI.ScalarNonlinearFunction(
                :*,
                Any[2.0, _sum_distances(MOI.VectorOfVariables(x[3:4]))],
            ),
            x[1],
            1.0,
        ],
    )
end

# The `SumDistances` constraints of `_nonlinear(x)` with the variables `t`
# replacing the `:sum_distances` subexpressions.
function _add_sum_distances(model, x, t)
    MOI.add_constraint(
        model,
        MOI.Utilities.operate(vcat, Float64, t[1], 3.0, x[1], x[2], 3.0),
        MathOptVRP.SumDistances(Float64.(DISTANCE), 2),
    )
    MOI.add_constraint(
        model,
        MOI.VectorAffineFunction{Float64}(MOI.VectorOfVariables([t[2]; x[3:4]])),
        MathOptVRP.SumDistances(Float64.(DISTANCE), 0),
    )
    return
end

# Functions that are not affine combinations of `:sum_distances`.
function _not_affine(x)
    nodes = MOI.VectorOfVariables(x)
    return [
        MOI.ScalarNonlinearFunction(:sin, Any[_sum_distances(nodes)]),
        MOI.ScalarNonlinearFunction(:*, Any[_sum_distances(nodes), x[1]]),
        MOI.ScalarNonlinearFunction(:sum_distances, Any[DISTANCE]),
        MOI.ScalarNonlinearFunction(:sum_distances, Any[DISTANCE, [x[1]]]),
    ]
end

# A backend supporting `SumDistances` but not `:sum_distances`.
MOI.Utilities.@model(
    SumDistancesModel,
    (),
    (MOI.LessThan,),
    (),
    (MathOptVRP.SumDistances,),
    (),
    (MOI.ScalarAffineFunction,),
    (),
    (MOI.VectorAffineFunction,),
    false,
)

function MOI.supports(
    ::SumDistancesModel,
    ::MOI.ObjectiveFunction{MOI.ScalarNonlinearFunction},
)
    return false
end
