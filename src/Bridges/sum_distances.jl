# Shared by `Constraint.SumDistancesBridge` and `Objective.SumDistancesBridge`:
# a `MOI.ScalarNonlinearFunction` that is an affine combination of
# `:sum_distances` subexpressions, built with `op_sum_distances`, is bridged to
# a `MOI.ScalarAffineFunction` in which each such subexpression is replaced by a
# new variable `total`, constrained by `[total; nodes] in SumDistances`.

# Whether the bridges below can rewrite `f`, that is, whether it only combines
# constants, variables, affine functions and `:sum_distances` subexpressions
# with `:+`, `:-` and products with constants.
function _is_affine_in_sum_distances(
    ::Union{Real,MOI.VariableIndex,MOI.ScalarAffineFunction},
)
    return true
end

_is_affine_in_sum_distances(::Any) = false

function _is_affine_in_sum_distances(f::MOI.ScalarNonlinearFunction)
    if f.head == :sum_distances
        return length(f.args) == 2 &&
               f.args[1] isa AbstractMatrix{<:Real} &&
               f.args[2] isa Union{MOI.VectorOfVariables,MOI.VectorAffineFunction}
    elseif f.head == :+ || f.head == :-
        return all(_is_affine_in_sum_distances, f.args)
    elseif f.head == :*
        return count(!(arg isa Real) for arg in f.args) <= 1 &&
               all(_is_affine_in_sum_distances, f.args)
    end
    return false
end

const _NOT_AFFINE =
    "Only affine combinations of `:sum_distances` can be bridged to `SumDistances`."

# The affine function equal to `f`, given that `_is_affine_in_sum_distances(f)`.
# The variables and `SumDistances` constraints that are added are pushed to
# `totals` and `sum_distances`.
function _replace_sum_distances(model, ::Type{T}, f::Real, totals, sum_distances) where {T}
    return MOI.ScalarAffineFunction{T}(MOI.ScalarAffineTerm{T}[], convert(T, f))
end

function _replace_sum_distances(
    model,
    ::Type{T},
    f::Union{MOI.VariableIndex,MOI.ScalarAffineFunction},
    totals,
    sum_distances,
) where {T}
    return convert(MOI.ScalarAffineFunction{T}, f)
end

function _replace_sum_distances(
    model,
    ::Type{T},
    f::MOI.ScalarNonlinearFunction,
    totals,
    sum_distances,
) where {T}
    if f.head == :sum_distances
        distance, nodes = f.args
        # A path visiting fewer than two nodes has length zero.
        if MOI.output_dimension(nodes) < 2
            return zero(MOI.ScalarAffineFunction{T})
        end
        total = MOI.add_variable(model)
        push!(totals, total)
        g = convert(
            MOI.VectorAffineFunction{T},
            MOI.Utilities.operate(vcat, T, total, nodes),
        )
        set = MathOptVRP.SumDistances(
            convert(Matrix{T}, distance),
            MOI.output_dimension(nodes) - 2,
        )
        push!(sum_distances, MOI.add_constraint(model, g, set))
        return convert(MOI.ScalarAffineFunction{T}, total)
    end
    args = [
        _replace_sum_distances(model, T, arg, totals, sum_distances) for
        arg in f.args
    ]
    if f.head == :+
        return MOI.Utilities.operate(+, T, args...)
    elseif f.head == :-
        return MOI.Utilities.operate(-, T, args...)
    end
    # A product in which all the arguments are constants except at most one.
    factor = prod(arg.constant for arg in args if isempty(arg.terms); init = one(T))
    i = findfirst(arg -> !isempty(arg.terms), args)
    if isnothing(i)
        return MOI.ScalarAffineFunction{T}(MOI.ScalarAffineTerm{T}[], factor)
    end
    return MOI.Utilities.operate(*, T, factor, args[i])
end

const _ConstraintIndices{T} = Vector{
    MOI.ConstraintIndex{MOI.VectorAffineFunction{T},MathOptVRP.SumDistances{T}},
}

# Methods shared by both bridges for the variables and `SumDistances`
# constraints that replace the `:sum_distances` subexpressions.

const _SumDistancesBridges{T} =
    Union{Constraint.SumDistancesBridge{T},Objective.SumDistancesBridge{T}}

function MOI.Bridges.added_constrained_variable_types(
    ::Type{<:_SumDistancesBridges},
)
    return Tuple{Type}[(MOI.Reals,)]
end

function MOI.get(bridge::_SumDistancesBridges, ::MOI.NumberOfVariables)::Int64
    return length(bridge.totals)
end

function MOI.get(bridge::_SumDistancesBridges, ::MOI.ListOfVariableIndices)
    return copy(bridge.totals)
end

function MOI.get(
    bridge::_SumDistancesBridges{T},
    ::MOI.NumberOfConstraints{MOI.VectorAffineFunction{T},MathOptVRP.SumDistances{T}},
)::Int64 where {T}
    return length(bridge.sum_distances)
end

function MOI.get(
    bridge::_SumDistancesBridges{T},
    ::MOI.ListOfConstraintIndices{MOI.VectorAffineFunction{T},MathOptVRP.SumDistances{T}},
) where {T}
    return copy(bridge.sum_distances)
end

function _delete_sum_distances(model::MOI.ModelLike, bridge::_SumDistancesBridges)
    MOI.delete(model, bridge.sum_distances)
    MOI.delete(model, bridge.totals)
    return
end
