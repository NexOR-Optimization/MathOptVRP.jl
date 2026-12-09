using JuMP
using MathOptVRP
using Test
import MathOptInterface as MOI

@testset "MathOptVRP" begin
    @testset "Permutation" begin
        s = MathOptVRP.Permutation(5)
        @test s.dimension == 5
        @test MOI.dimension(s) == 5
    end

    @testset "Partition" begin
        s = MathOptVRP.Partition(4, 3)
        @test s.num_clients == 4
        @test s.num_trucks == 3
        @test MOI.dimension(s) == 12

        # JuMP `@variable(model, x[1:nc, 1:nt] in Partition(nc, nt))` goes
        # through `build_variable(::Function, ::Matrix, ::Partition)`.
        model = Model()
        @variable(model, x[1:4, 1:3] in MathOptVRP.Partition(4, 3))
        @test size(x) == (4, 3)
        @test eltype(x) === VariableRef
        # Wrong shape errors via the error function passed by the macro.
        @test_throws ErrorException @variable(
            model,
            y[1:2, 1:3] in MathOptVRP.Partition(4, 3)
        )
    end

    @testset "Permutation <=> Partition conversion" begin
        @test convert(MathOptVRP.Partition, MathOptVRP.Permutation(5)) ==
              MathOptVRP.Partition(5, 1)
        @test convert(MathOptVRP.Permutation, MathOptVRP.Partition(5, 1)) ==
              MathOptVRP.Permutation(5)
        @test_throws InexactError convert(
            MathOptVRP.Permutation,
            MathOptVRP.Partition(5, 2),
        )
    end

    @testset "Partition <=> PartitionPD conversion" begin
        @test convert(MathOptVRP.PartitionPD, MathOptVRP.Partition(5, 2)) ==
              MathOptVRP.PartitionPD(5, 0, 2)
        @test convert(MathOptVRP.Partition, MathOptVRP.PartitionPD(5, 0, 2)) ==
              MathOptVRP.Partition(5, 2)
        @test_throws InexactError convert(
            MathOptVRP.Partition,
            MathOptVRP.PartitionPD(3, 1, 2),
        )
    end

    @testset "PartitionPD" begin
        s = MathOptVRP.PartitionPD(2, 3, 4)  # 2 services + 2*3 pd = 8 rows, 4 trucks
        @test s.num_services == 2
        @test s.num_pickup_deliveries == 3
        @test s.num_trucks == 4
        @test MathOptVRP._pd_n_total(s) == 8
        @test MOI.dimension(s) == 32

        model = Model()
        @variable(model, x[1:8, 1:4] in MathOptVRP.PartitionPD(2, 3, 4))
        @test size(x) == (8, 4)
        @test_throws ErrorException @variable(
            model,
            y[1:5, 1:4] in MathOptVRP.PartitionPD(2, 3, 4)
        )
    end

    @testset "TimeWindows" begin
        travel = [0 1 2; 1 0 3; 2 3 0]
        earliest = [0, 0, 0]
        latest = [10, 10, 10]
        service = [1, 1, 0]
        s = MathOptVRP.TimeWindows{MathOptVRP.WITHOUT_START_TIME}(
            travel, earliest, latest, service, 2,
        )
        @test s.travel === travel
        @test s.earliest === earliest
        @test s.latest === latest
        @test s.service === service
        @test MOI.dimension(s) == 5
        exposed = MathOptVRP.TimeWindows{MathOptVRP.WITH_START_TIME}(
            travel, earliest, latest, service, 2,
        )
        @test MOI.dimension(exposed) == 8
        # The fields of a concrete type, as for the default constructor.
        T = typeof(s)
        @test T(travel, earliest, latest, service, 2) == s
        @test MOI.dimension(T(travel, earliest, latest, service)) == 5
        @test_throws DimensionMismatch T(travel, earliest, latest, [0], 2)
        # `Base.copy` returns the same logically-immutable set.
        @test Base.copy(s) === s
    end

    @testset "Capacity" begin
        s = MathOptVRP.Capacity([1, -1, 2, -2], 5)
        @test s.delta == [1, -1, 2, -2]
        @test s.capacity == 5
        @test MOI.dimension(s) == 4
        @test Base.copy(s) === s
    end

    @testset "CapacitatedTimeWindows" begin
        travel = zeros(Int, 4, 4)
        s = MathOptVRP.CapacitatedTimeWindows(
            travel,
            [0, 0, 0],
            [10, 10, 10],
            2,
            1,
            [1, -1, 0],
            5,
        )
        @test s.fixed_time == 2
        @test s.slope == 1
        @test s.capacity == 5
        @test MOI.dimension(s) == 3 + 3
        @test Base.copy(s) === s
    end

    @testset "RouteCompatibility" begin
        s = MathOptVRP.RouteCompatibility(Bool[true, false, true])
        @test s.allowed == Bool[true, false, true]
        @test MOI.dimension(s) == 3
        @test Base.copy(s) === s
    end

    @testset "RouteOrder" begin
        s = MathOptVRP.RouteOrder(
            Bool[true, false, false], Bool[false, false, true],
        )
        @test s.before == Bool[true, false, false]
        @test s.after == Bool[false, false, true]
        @test MOI.dimension(s) == 3
        @test Base.copy(s) === s
        @test_throws DimensionMismatch MathOptVRP.RouteOrder(
            Bool[true], Bool[false, true],
        )
        @test_throws ArgumentError MathOptVRP.RouteOrder(
            Bool[true, false], Bool[true, false],
        )
    end

    @testset "RouteExtremities" begin
        members = Bool[true, false, true]
        s = MathOptVRP.RouteExtremities(members)
        @test s.members == members
        @test MOI.dimension(s) == 3
        @test Base.copy(s) === s
    end

    @testset "sum_distances / op_sum_distances" begin
        dist = [0 1 2; 4 0 3; 5 6 0]
        # The path is not closed and zero entries are skipped.
        @test MathOptVRP.sum_distances(dist, [3, 1, 2]) == 5 + 1
        @test MathOptVRP.sum_distances(dist, [3, 1, 2, 3]) == 5 + 1 + 3
        @test MathOptVRP.sum_distances(dist, [3, 1, 0, 0, 2]) == 5 + 1
        # An empty route goes from its first to its last node.
        @test MathOptVRP.sum_distances(dist, [3, 0, 0, 1]) == 5
        @test MathOptVRP.sum_distances(dist, [3, 0, 0, 3]) == 0
        @test MathOptVRP.sum_distances(dist, Int[]) == 0

        # `op_sum_distances` is a `NonlinearOperator` over `:sum_distances`.
        @test MathOptVRP.op_sum_distances isa JuMP.NonlinearOperator
        @test MathOptVRP.op_sum_distances.head === :sum_distances

        # When called with a JuMP-tainted argument it builds a
        # `GenericNonlinearExpr` rather than calling the stub `func`.
        model = Model()
        @variable(model, nodes[1:3] in MathOptVRP.Permutation(3))
        dist = [0 1 2; 1 0 3; 2 3 0]
        expr = MathOptVRP.op_sum_distances(dist, nodes)
        @test expr isa JuMP.GenericNonlinearExpr
        @test expr.head === :sum_distances
        @test expr.args[1] === dist
        @test expr.args[2] === nodes
    end

    @testset "defined route values" begin
        empty_set = MathOptVRP.IsEmpty(3)
        @test empty_set.num_items == 3
        @test MOI.dimension(empty_set) == 4
        sum_set = MathOptVRP.SumGetIndex([2, 3, 5])
        @test sum_set.values == [2, 3, 5]
        @test MOI.dimension(sum_set) == 4
        @test copy(sum_set) === sum_set
        distance = [0 4 6; 4 0 3; 6 3 0]
        distances = MathOptVRP.SumDistances(distance)
        @test distances.num_items == 2
        @test MOI.dimension(distances) == 2 + 3
        @test copy(distances) === distances
        @test distances == MathOptVRP.SumDistances(Float64.(distance))
        @test hash(distances) == hash(MathOptVRP.SumDistances(Float64.(distance)))
        @test distances != MathOptVRP.SumDistances(distance, 1)
        @test MOI.dimension(MathOptVRP.SumDistances(distance, 5)) == 5 + 3
        @test_throws ArgumentError MathOptVRP.SumDistances(distance, -1)
        @test_throws DimensionMismatch MathOptVRP.SumDistances(distance[:, 1:2], 2)
    end

    @testset "VehicleSchedule" begin
        travel = [0 4 6; 4 0 3; 6 3 0]
        s = MathOptVRP.VehicleSchedule(
            travel, 3, [0, 0], [100, 100], [5, 5];
            day = (0, 200), num_trips = 4, reload = [1, 2],
            break_length = 30, break_window = (50, 80),
        )
        @test s.day_earliest == 0 && s.day_latest == 200
        @test s.break_from == 50 && s.break_to == 80
        @test s.first_service == 0 && s.reload == [1, 2]
        @test MOI.dimension(s) == 2 + 2 * 4 + 2 * 5
        @test copy(s) === s
        # The fields of the concrete type, as for the default constructor.
        T = typeof(s)
        fields = [getfield(s, f) for f in fieldnames(T)]
        @test T(fields...) == s
        @test MathOptVRP.VehicleSchedule(fields...) == s
        @test_throws DimensionMismatch MathOptVRP.VehicleSchedule(
            travel, 3, [0], [100, 100], [5, 5]; day = (0, 200),
        )
        @test_throws ArgumentError MathOptVRP.VehicleSchedule(
            travel, 4, [0, 0], [100, 100], [5, 5]; day = (0, 200),
        )
        @test_throws ArgumentError MathOptVRP.VehicleSchedule(
            travel, 3, [0, 0], [100, 100], [5, 5]; day = (0, 200), num_trips = 0,
        )
    end

    include("MOF.jl")

    include("Bridges/Variable/set_conversion.jl")
    include("Bridges/Constraint/sum_distances.jl")
    include("Bridges/Objective/sum_distances.jl")
    include("Bridges/sum_distances.jl")

    if VERSION.major == 1 && VERSION.minor == 10
        include("test_ortools.jl")
    end

    @testset "JuMP overrides (type piracy)" begin
        # Plain numeric arrays: now treated as real, so they pass the
        # `_throw_if_not_real` check when used as leaves of nonlinear expressions.
        @test JuMP._is_real(Int[1, 2, 3])
        @test JuMP._is_real(zeros(Int, 2, 2))
        @test JuMP._is_real([1.0, 2.0])

        # Arrays of JuMP scalars (VariableRef, AffExpr, ...): also real.
        model = Model()
        @variable(model, w[1:3])
        @test JuMP._is_real(w)
        @test JuMP._is_real([w[1] + 1, w[2]])    # Vector{AffExpr}

        # `moi_function(::Array)` broadcasts elementwise. JuMP already has
        # specialised methods for `Vector{VariableRef}` etc., so the pirated
        # method only fires for arrays JuMP has no native method for —
        # constant matrices and `Vector{Any}` (the shape produced by
        # `vcat(::Int, vars, ::Int)`).
        @test JuMP.moi_function([1 2; 3 4]) == [1 2; 3 4]
        mixed = Any[1, w[1], 2]
        moi_mixed = JuMP.moi_function(mixed)
        @test length(moi_mixed) == 3
        @test moi_mixed[1] == 1
        @test moi_mixed[2] isa MOI.VariableIndex
        @test moi_mixed[3] == 2

        # `variable_ref_type` picks the variable-ref type out of an array
        # of JuMP scalars, so `NonlinearOperator` dispatch sees the array
        # as JuMP-tainted.
        @test JuMP.variable_ref_type(JuMP.GenericNonlinearExpr, w) === VariableRef
        @test JuMP.variable_ref_type(
            JuMP.GenericNonlinearExpr,
            [w[1] + 1, w[2]],
        ) === VariableRef
    end
end
