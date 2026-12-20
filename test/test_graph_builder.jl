@testset "Graph builder initialization" begin

    state = GraphBuildState()

    @test state.graph isa GeometricGraph
    @test isempty(state.graph.nodes)
    @test isempty(state.graph.edges)
    @test isempty(state.node_obstacle)
end


@testset "Graph builder node creation" begin

    state = GraphBuildState()

    id1 = add_or_get_node!(
        state,
        point2(0, 0),
        :start
    )

    id2 = add_or_get_node!(
        state,
        point2(10, 0),
        :goal
    )

    @test id1 == 1
    @test id2 == 2

    @test state.graph.nodes[1].kind == :start
    @test state.graph.nodes[2].kind == :goal

    @test length(state.graph.nodes) == 2
    @test length(state.node_obstacle) == 2
end


@testset "Graph builder node deduplication" begin

    state = GraphBuildState()

    id1 = add_or_get_node!(
        state,
        point2(3, 4),
        :tangent
    )

    # Exactly the same point.
    id2 = add_or_get_node!(
        state,
        point2(3, 4),
        :tangent
    )

    @test id1 == id2
    @test length(state.graph.nodes) == 1

    # A nearby point within tolerance.
    id3 = add_or_get_node!(
        state,
        point2(3.000000001, 4),
        :tangent;
        tolerance = 1e-8
    )

    @test id3 == id1
    @test length(state.graph.nodes) == 1

    # A point outside tolerance.
    id4 = add_or_get_node!(
        state,
        point2(3.001, 4),
        :tangent;
        tolerance = 1e-8
    )

    @test id4 != id1
    @test length(state.graph.nodes) == 2
end


@testset "Start and goal node identity" begin

    state = GraphBuildState()

    start_id = add_or_get_node!(
        state,
        point2(5, 5),
        :start
    )

    goal_id = add_or_get_node!(
        state,
        point2(5, 5),
        :goal
    )

    @test start_id != goal_id
    @test length(state.graph.nodes) == 2

    @test state.graph.nodes[start_id].kind == :start
    @test state.graph.nodes[goal_id].kind == :goal
end


@testset "Tangent nodes reuse terminal nodes" begin

    state = GraphBuildState()

    start_id = add_or_get_node!(
        state,
        point2(0, 0),
        :start
    )

    tangent_id = add_or_get_node!(
        state,
        point2(0, 0),
        :tangent;
        obstacle_index = 1
    )

    @test tangent_id == start_id
    @test length(state.graph.nodes) == 1
    @test state.node_obstacle[start_id] == 1

    @test state.graph.nodes[start_id].kind == :start
end


@testset "Obstacle association" begin

    state = GraphBuildState()

    id = add_or_get_node!(
        state,
        point2(2, 3),
        :tangent;
        obstacle_index = 2
    )

    @test state.node_obstacle[id] == 2

    # Re-registering the same obstacle is allowed.
    @test register_obstacle!(state, id, 2) == id

    # A conflicting obstacle association is rejected.
    @test_throws ArgumentError register_obstacle!(
        state,
        id,
        3
    )
end


@testset "Graph builder input validation" begin

    state = GraphBuildState()

    @test_throws ArgumentError add_or_get_node!(
        state,
        point2(0, 0),
        :unknown
    )

    @test_throws ArgumentError add_or_get_node!(
        state,
        point2(0, 0),
        :start;
        tolerance = -1.0
    )

    @test_throws ArgumentError add_or_get_node!(
        state,
        point2(0, 0),
        :start;
        tolerance = Inf
    )

    @test_throws ArgumentError add_or_get_node!(
        state,
        point2(0, 0),
        :tangent;
        obstacle_index = 0
    )

    @test_throws ArgumentError register_obstacle!(
        state,
        1,
        2
    )
end
