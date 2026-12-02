# Solver-agnostic JuMP nonlinear operator for sequence distance.
# A solver wrapper recognises `MOI.ScalarNonlinearFunction` with head
# `:sum_distances` and lowers it into its own modelling primitives.

"""
    sum_distances(distance, nodes)

Length of the path that visits the nonzero entries of `nodes` in order, that
is, the sum of `distance[i, j]` over each pair of consecutive nonzero entries
`i` and `j`.

The zero entries are skipped so that `nodes` may contain a column of a
[`Partition`](@ref), whose unused slots are zero. The path is not closed: pass
`[first; route; last]` for a route from `first` to `last`, with `first ==
last` for a closed tour. If `route` is empty, the length is therefore
`distance[first, last]`.

Solvers recognise this function in a `MOI.ScalarNonlinearFunction` with head
`:sum_distances` built by [`op_sum_distances`](@ref); the method defined here
for integer `nodes` gives its value.
"""
function sum_distances(distance::AbstractMatrix, nodes::AbstractVector{<:Integer})
    total = zero(eltype(distance))
    previous = 0
    for node in nodes
        if iszero(node)
            continue
        end
        if !iszero(previous)
            total += distance[previous, node]
        end
        previous = node
    end
    return total
end

"""
    op_sum_distances

`JuMP.NonlinearOperator` wrapping [`sum_distances`](@ref). When called
with at least one JuMP-tainted argument it constructs a
`GenericNonlinearExpr` with head `:sum_distances`.
"""
const op_sum_distances = JuMP.NonlinearOperator(sum_distances, :sum_distances)
