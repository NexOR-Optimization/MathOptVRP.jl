module Bridges

import MathOptInterface as MOI
import JuMP
import MathOptVRP

include("Variable/Variable.jl")
include("Constraint/Constraint.jl")
include("Objective/Objective.jl")
include("sum_distances.jl")

const _ALL_BRIDGE_TYPES = Any[
    Variable.PermutationToPartitionBridge,
    Variable.PartitionToPartitionPDBridge,
    Constraint.SumDistancesBridge,
    Objective.SumDistancesBridge,
]

"""
    add_all_bridges(model::MOI.ModelLike, ::Type{T} = Float64)

Add all `MathOptVRP` bridges to `model`. The model is typically a
[`MOI.Bridges.LazyBridgeOptimizer`](@ref), allowing a backend that supports
[`PartitionPD`](@ref) as its most general route constructor to also accept
[`Partition`](@ref) and [`Permutation`](@ref) variables, and a backend that
supports [`SumDistances`](@ref) to also accept [`op_sum_distances`](@ref) in
the objective and in constraints.
"""
function add_all_bridges(model::MOI.ModelLike, ::Type{T} = Float64) where {T}
    for bridge_type in _ALL_BRIDGE_TYPES
        MOI.Bridges.add_bridge(model, bridge_type{T})
    end
    return
end

function add_all_bridges(
    model::JuMP.GenericModel{T},
    ::Type{U} = T,
) where {T,U}
    for bridge_type in Bridges._ALL_BRIDGE_TYPES
        JuMP.add_bridge(model, bridge_type; coefficient_type = U)
    end
    return
end

end # module Bridges
