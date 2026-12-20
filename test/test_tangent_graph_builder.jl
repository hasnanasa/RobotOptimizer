@testset "Tangent graph builder" begin

    @testset "Valid candidate creates two directed edges" begin
        obstacle = Circle(point2(5, 5), 1.0)

        env = Environment(
            point2(0, 0),
            point2(10, 0),
            [obstacle];
            robot_radius=0.0,
            safety_margin=0.0
        )

        state = GraphBuildState()

        candidate = TangentCandidate(
            :start,
            point2(0, 0),
            point2(5, 4),
            nothing,
            1
        )

        count = add_valid_tangent_edges!(
            state,
            env,
            [candidate]
        )

        @test count == 2
        @test length(state.graph.nodes) == 2
        @test length(state.graph.edges) == 2

        @test state.graph.edges[1].from == 1
        @test state.graph.edges[1].to == 2

        @test state.graph.edges[2].from == 2
        @test state.graph.edges[2].to == 1
    end

    @testset "Blocked candidate creates no edges" begin
        obstacles = [
            Circle(point2(5, 5), 1.0),
            Circle(point2(2.5, 2), 0.5)
        ]

        env = Environment(
            point2(0, 0),
            point2(10, 0),
            obstacles;
            robot_radius=0.0,
            safety_margin=0.0
        )

        state = GraphBuildState()

        candidate = TangentCandidate(
            :start,
            point2(0, 0),
            point2(5, 4),
            nothing,
            1
        )

        count = add_valid_tangent_edges!(
            state,
            env,
            [candidate]
        )

        @test count == 0
        @test isempty(state.graph.nodes)
        @test isempty(state.graph.edges)
    end

    @testset "Zero-length segment creates no edge" begin
        obstacle = Circle(point2(0, 0), 2.0)

        env = Environment(
            point2(2, 0),
            point2(6, 0),
            [obstacle];
            robot_radius=0.0,
            safety_margin=0.0
        )

        state = GraphBuildState()

        candidate = TangentCandidate(
            :start,
            point2(2, 0),
            point2(2, 0),
            nothing,
            1
        )

        count = add_valid_tangent_edges!(
            state,
            env,
            [candidate]
        )

        @test count == 0
        @test length(state.graph.nodes) == 1
        @test isempty(state.graph.edges)
    end

    @testset "Invalid tolerance" begin
        env = Environment(
            point2(0, 0),
            point2(10, 0),
            Circle[];
            robot_radius=0.0,
            safety_margin=0.0
        )

        state = GraphBuildState()

        @test_throws ArgumentError add_valid_tangent_edges!(
            state,
            env,
            TangentCandidate[];
            tolerance=-1.0
        )
    end
end
