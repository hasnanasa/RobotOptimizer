
@testset "Dijkstra shortest path" begin

    @testset "Direct path without obstacles" begin
        env = Environment(
            point2(0, 0),
            point2(10, 0),
            Circle[];
            robot_radius=0.5
        )

        state = build_navigation_graph(env)
        result = shortest_path(state.graph, 1, 2)

        @test result.found
        @test result.total_distance ≈ 10.0
        @test path_length(result.path) ≈ result.total_distance
        @test length(result.path.primitives) == 1
        @test validate_path(result.path, env).valid
    end

    @testset "One circular obstacle" begin
        env = Environment(
            point2(0, 0),
            point2(10, 0),
            [Circle(point2(5, 0), 1.0)];
            robot_radius=0.5
        )

        state = build_navigation_graph(env)
        result = shortest_path(state.graph, 1, 2)

        @test result.found
        @test result.total_distance > 10.0
        @test path_length(result.path) ≈ result.total_distance
        @test any(p -> p isa CircularArc, result.path.primitives)
        @test validate_path(result.path, env).valid
    end

    @testset "Two aligned obstacles" begin
        env = Environment(
            point2(0, 0),
            point2(13, 0),
            [
                Circle(point2(4, 0), 1.0),
                Circle(point2(9, 0), 1.0)
            ];
            robot_radius=0.5
        )

        state = build_navigation_graph(env)
        result = shortest_path(state.graph, 1, 2)

        @test result.found
        @test result.total_distance > 13.0
        @test path_length(result.path) ≈ result.total_distance
        @test count(p -> p isa CircularArc, result.path.primitives) >= 2
        @test validate_path(result.path, env).valid
    end

    @testset "Two offset obstacles" begin
        env = Environment(
            point2(0, 0),
            point2(12, 0),
            [
                Circle(point2(4, 2), 1.0),
                Circle(point2(8, -2), 1.0)
            ];
            robot_radius=0.5
        )

        state = build_navigation_graph(env)
        result = shortest_path(state.graph, 1, 2)

        @test result.found
        @test result.total_distance ≈ 12.0
        @test path_length(result.path) ≈ result.total_distance
        @test validate_path(result.path, env).valid
    end

    @testset "Unreachable destination" begin
        graph = GeometricGraph()

        add_node!(graph, GraphNode(1, point2(0, 0), :start))
        add_node!(graph, GraphNode(2, point2(10, 0), :goal))

        result = shortest_path(graph, 1, 2)

        @test !result.found
        @test result.path === nothing
        @test result.total_distance == Inf
        @test isempty(result.node_ids)
        @test isempty(result.edge_ids)
    end

    @testset "Invalid node IDs" begin
        graph = GeometricGraph()

        add_node!(graph, GraphNode(1, point2(0, 0), :start))

        @test_throws ArgumentError shortest_path(graph, 0, 1)
        @test_throws ArgumentError shortest_path(graph, 1, 2)
    end

    @testset "Same start and goal node" begin
        graph = GeometricGraph()

        add_node!(graph, GraphNode(1, point2(0, 0), :start))

        result = shortest_path(graph, 1, 1)

        @test result.found
        @test result.total_distance == 0.0
        @test isempty(result.path.primitives)
        @test result.node_ids == [1]
        @test isempty(result.edge_ids)
    end

    @testset "Start on obstacle boundary" begin
        env = Environment(
            point2(2, 0),
            point2(6, 0),
            [Circle(point2(0, 0), 2.0)];
            robot_radius=0.0,
            safety_margin=0.0
        )

        state = build_navigation_graph(env)

        @test state.node_obstacle[1] == 1

        result = shortest_path(state.graph, 1, 2)

        @test result.found
        @test result.total_distance ≈ 4.0
        @test path_length(result.path) ≈ 4.0
        @test validate_path(result.path, env).valid
    end

    @testset "Goal on obstacle boundary" begin
        env = Environment(
            point2(-6, 0),
            point2(-2, 0),
            [Circle(point2(0, 0), 2.0)];
            robot_radius=0.0,
            safety_margin=0.0
        )

        state = build_navigation_graph(env)

        @test state.node_obstacle[2] == 1

        result = shortest_path(state.graph, 1, 2)

        @test result.found
        @test result.total_distance ≈ 4.0
        @test path_length(result.path) ≈ 4.0
        @test validate_path(result.path, env).valid
    end
	
    @testset "Identical start and goal positions" begin
        env = Environment(
            point2(3, 4),
            point2(3, 4),
            Circle[];
            robot_radius=0.5
        )

        state = build_navigation_graph(env)

        # The graph preserves separate start and goal identities.
        @test length(state.graph.nodes) == 2
        @test state.graph.nodes[1].kind == :start
        @test state.graph.nodes[2].kind == :goal

        result = shortest_path(state.graph, 1, 2)

        @test result.found
        @test result.total_distance == 0.0
        @test isempty(result.path.primitives)
        @test result.node_ids == [1, 2]
        @test isempty(result.edge_ids)
        @test path_length(result.path) == 0.0
        @test travel_time(result.path, env.speed) == 0.0
        @test validate_path(result.path, env).valid
    end

end
