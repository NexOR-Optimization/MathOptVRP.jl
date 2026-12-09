"""
    SumDistancesBridge{T} <: MOI.Bridges.Objective.AbstractBridge

Bridges a `MOI.ScalarNonlinearFunction` objective to a
`MOI.ScalarAffineFunction{T}` objective, where the nonlinear function is an
affine combination of [`MathOptVRP.op_sum_distances`](@ref) subexpressions:
each of them is replaced by a new variable `total` with the constraint
`[total; nodes] in SumDistances(distance, length(nodes) - 2)`.

This allows minimizing the length of the routes in a backend that supports
[`MathOptVRP.SumDistances`](@ref) but not `:sum_distances`, without the slack
variable of `MOI.Bridges.Objective.SlackBridge` followed by
[`Constraint.SumDistancesBridge`](@ref).
"""
struct SumDistancesBridge{T} <: MOI.Bridges.Objective.AbstractBridge
    func::MOI.ScalarNonlinearFunction
    totals::Vector{MOI.VariableIndex}
    sum_distances::Vector{
        MOI.ConstraintIndex{MOI.VectorAffineFunction{T},MathOptVRP.SumDistances{T}},
    }
end

function MOI.Bridges.Objective.bridge_objective(
    ::Type{SumDistancesBridge{T}},
    model::MOI.ModelLike,
    func::MOI.ScalarNonlinearFunction,
) where {T}
    if !MathOptVRP.Bridges._is_affine_in_sum_distances(func)
        throw(MOI.UnsupportedAttribute(
            MOI.ObjectiveFunction{MOI.ScalarNonlinearFunction}(),
            MathOptVRP.Bridges._NOT_AFFINE,
        ))
    end
    totals = MOI.VariableIndex[]
    sum_distances = MathOptVRP.Bridges._ConstraintIndices{T}()
    f = MathOptVRP.Bridges._replace_sum_distances(
        model,
        T,
        func,
        totals,
        sum_distances,
    )
    MOI.set(model, MOI.ObjectiveFunction{MOI.ScalarAffineFunction{T}}(), f)
    return SumDistancesBridge{T}(func, totals, sum_distances)
end

function MOI.Bridges.Objective.supports_objective_function(
    ::Type{<:SumDistancesBridge},
    ::Type{MOI.ScalarNonlinearFunction},
)
    return true
end

function MOI.Bridges.Objective.concrete_bridge_type(
    ::Type{<:SumDistancesBridge{T}},
    ::Type{MOI.ScalarNonlinearFunction},
) where {T}
    return SumDistancesBridge{T}
end

function MOI.Bridges.set_objective_function_type(
    ::Type{SumDistancesBridge{T}},
) where {T}
    return MOI.ScalarAffineFunction{T}
end

function MOI.Bridges.added_constraint_types(
    ::Type{SumDistancesBridge{T}},
) where {T}
    return Tuple{Type,Type}[(MOI.VectorAffineFunction{T}, MathOptVRP.SumDistances{T})]
end

function MOI.get(
    ::MOI.ModelLike,
    ::MOI.ObjectiveFunction{MOI.ScalarNonlinearFunction},
    bridge::SumDistancesBridge,
)
    return copy(bridge.func)
end

function MOI.get(
    model::MOI.ModelLike,
    attr::MOI.Bridges.ObjectiveFunctionValue{MOI.ScalarNonlinearFunction},
    ::SumDistancesBridge{T},
) where {T}
    affine = MOI.ScalarAffineFunction{T}
    return MOI.get(model, MOI.Bridges.ObjectiveFunctionValue{affine}(attr.result_index))
end

# The objective is affine for both senses.
function MOI.set(
    ::MOI.ModelLike,
    ::MOI.ObjectiveSense,
    ::SumDistancesBridge,
    ::MOI.OptimizationSense,
)
    return
end

function MOI.delete(model::MOI.ModelLike, bridge::SumDistancesBridge)
    MathOptVRP.Bridges._delete_sum_distances(model, bridge)
    return
end
