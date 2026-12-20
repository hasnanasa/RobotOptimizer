@testset "Navigation graph builder" begin

    @testset "Environment without obstacles" begin

        env = Environment(
            point2(0, 0),
            point2(10, 0),
            Circle[];
            robot_radius=0.0,
            safety_margin=0.0
        )

        state = build_navigation_graph(env)

        @test length(state.graph.nodes) == 2
        @test length(state.graph.edges) == 2

        @test state.graph.nodes[1].kind == :start
        @test state.graph.nodes[2].kind == :goal

        @test state.graph.edges[1].weight ≈ 10.0
        @test state.graph.edges[2].weight ≈ 10.0
    end

    @testset "Clear direct path is included" begin

        env = Environment(
            point2(0, 0),
            point2(10, 0),
            [Circle(point2(5, 5), 1.0)];
            robot_radius=0.0,
            safety_margin=0.0
        )

        state = build_navigation_graph(env)

        direct_edges = [
            edge
            for edge in state.graph.edges
            if edge.from == 1 && edge.to == 2
        ]

        @test !isempty(direct_edges)
        @test direct_edges[1].weight ≈ 10.0
    end

    @testset "Blocked direct path is excluded" begin

        env = Environment(
            point2(0, 0),
            point2(10, 0),
            [Circle(point2(5, 0), 1.0)];
            robot_radius=0.0,
            safety_margin=0.0
        )

        state = build_navigation_graph(env)

        direct_edges = [
            edge
            for edge in state.graph.edges
            if edge.from == 1 && edge.to == 2 &&
               edge.primitive isa LineSegment
        ]

        @test isempty(direct_edges)
    end

    @testset "Graph state remains consistent" begin

        env = Environment(
            point2(0, 0),
            point2(10, 0),
            [Circle(point2(5, 5), 1.0)];
            robot_radius=0.0,
            safety_margin=0.0
        )

        state = build_navigation_graph(env)

        @test length(state.node_obstacle) ==
              length(state.graph.nodes)

        @test length(state.graph.adjacency) ==
              length(state.graph.nodes)

        @test all(
            edge.from <= length(state.graph.nodes) &&
            edge.to <= length(state.graph.nodes)
            for edge in state.graph.edges
        )
    end

    @testset "Invalid tolerance is rejected" begin

        env = Environment(
            point2(0, 0),
            point2(10, 0),
            Circle[];
            robot_radius=0.0,
            safety_margin=0.0
        )

        @test_throws ArgumentError build_navigation_graph(
            env;
            tolerance=-1.0
        )
    end
end
