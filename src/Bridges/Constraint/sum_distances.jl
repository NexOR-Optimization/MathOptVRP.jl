"""
    SumDistancesBridge{T,S} <: MOI.Bridges.Constraint.AbstractBridge

Bridges `MOI.ScalarNonlinearFunction`-in-`S` to
`MOI.ScalarAffineFunction{T}`-in-`S`, where the nonlinear function is an affine
combination of [`MathOptVRP.op_sum_distances`](@ref) subexpressions: each of
them is replaced by a new variable `total` with the constraint
`[total; nodes] in SumDistances(distance, length(nodes) - 2)`.

This allows bounding the length of a route in a backend that supports
[`MathOptVRP.SumDistances`](@ref) but not `:sum_distances`. A nonlinear
objective may also use this bridge through `MOI.Bridges.Objective.SlackBridge`,
but [`Objective.SumDistancesBridge`](@ref) does not need a slack variable.
"""
struct SumDistancesBridge{T,S<:MOI.AbstractScalarSet} <:
       MOI.Bridges.Constraint.AbstractBridge
    func::MOI.ScalarNonlinearFunction
    totals::Vector{MOI.VariableIndex}
    sum_distances::Vector{
        MOI.ConstraintIndex{MOI.VectorAffineFunction{T},MathOptVRP.SumDistances{T}},
    }
    # The constant of the affine function, which is moved to the set of
    # `constraint`.
    constant::T
    constraint::MOI.ConstraintIndex{MOI.ScalarAffineFunction{T},S}
end

function MOI.Bridges.Constraint.bridge_constraint(
    ::Type{SumDistancesBridge{T,S}},
    model::MOI.ModelLike,
    func::MOI.ScalarNonlinearFunction,
    set::S,
) where {T,S}
    if !MathOptVRP.Bridges._is_affine_in_sum_distances(func)
        throw(MOI.UnsupportedConstraint{MOI.ScalarNonlinearFunction,S}(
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
    constant = MOI.constant(f)
    constraint = MOI.Utilities.normalize_and_add_constraint(model, f, set)
    return SumDistancesBridge{T,S}(func, totals, sum_distances, constant, constraint)
end

function MOI.supports_constraint(
    ::Type{<:SumDistancesBridge{T}},
    ::Type{MOI.ScalarNonlinearFunction},
    ::Type{<:MOI.AbstractScalarSet},
) where {T}
    return true
end

function MOI.Bridges.Constraint.concrete_bridge_type(
    ::Type{<:SumDistancesBridge{T}},
    ::Type{MOI.ScalarNonlinearFunction},
    ::Type{S},
) where {T,S<:MOI.AbstractScalarSet}
    return SumDistancesBridge{T,S}
end

function MOI.Bridges.added_constraint_types(
    ::Type{SumDistancesBridge{T,S}},
) where {T,S}
    return Tuple{Type,Type}[
        (MOI.ScalarAffineFunction{T}, S),
        (MOI.VectorAffineFunction{T}, MathOptVRP.SumDistances{T}),
    ]
end

function MOI.get(
    ::SumDistancesBridge{T,S},
    ::MOI.NumberOfConstraints{MOI.ScalarAffineFunction{T},S},
)::Int64 where {T,S}
    return 1
end

function MOI.get(
    bridge::SumDistancesBridge{T,S},
    ::MOI.ListOfConstraintIndices{MOI.ScalarAffineFunction{T},S},
) where {T,S}
    return [bridge.constraint]
end

function MOI.get(
    ::MOI.ModelLike,
    ::MOI.ConstraintFunction,
    bridge::SumDistancesBridge,
)
    return copy(bridge.func)
end

function MOI.get(
    model::MOI.ModelLike,
    attr::MOI.ConstraintSet,
    bridge::SumDistancesBridge,
)
    set = MOI.get(model, attr, bridge.constraint)
    return MOI.Utilities.shift_constant(set, bridge.constant)
end

function MOI.get(
    model::MOI.ModelLike,
    attr::MOI.ConstraintPrimal,
    bridge::SumDistancesBridge,
)
    return MOI.get(model, attr, bridge.constraint) + bridge.constant
end

function MOI.delete(model::MOI.ModelLike, bridge::SumDistancesBridge)
    MOI.delete(model, bridge.constraint)
    MathOptVRP.Bridges._delete_sum_distances(model, bridge)
    return
end
