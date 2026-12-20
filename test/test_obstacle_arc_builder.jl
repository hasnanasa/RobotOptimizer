@testset "Obstacle arc graph builder" begin

    @testset "Two contact points create four directed arc edges" begin

        circle = Circle(point2(0, 0), 2.0)

        env = Environment(
            point2(-5, 0),
            point2(5, 0),
            [circle];
            robot_radius=0.0,
            safety_margin=0.0
        )

        state = GraphBuildState()

        id1 = add_or_get_node!(
            state,
            point2(2, 0),
            :tangent;
            obstacle_index=1
        )

        id2 = add_or_get_node!(
            state,
            point2(0, 2),
            :tangent;
            obstacle_index=1
        )

        count = add_obstacle_arc_edges!(state, env)

        @test count == 4
        @test length(state.graph.edges) == 4

        weights = sort([edge.weight for edge in state.graph.edges])

        @test isapprox(weights[1], π; atol=1e-8)
        @test isapprox(weights[2], π; atol=1e-8)
        @test isapprox(weights[3], 3π; atol=1e-8)
        @test isapprox(weights[4], 3π; atol=1e-8)
    end

    @testset "Single contact point creates no arc" begin

        circle = Circle(point2(0, 0), 2.0)

        env = Environment(
            point2(-5, 0),
            point2(5, 0),
            [circle];
            robot_radius=0.0,
            safety_margin=0.0
        )

        state = GraphBuildState()

        add_or_get_node!(
            state,
            point2(2, 0),
            :tangent;
            obstacle_index=1
        )

        count = add_obstacle_arc_edges!(state, env)

        @test count == 0
        @test isempty(state.graph.edges)
    end

    @testset "Reverse arcs have correct endpoints" begin

        circle = Circle(point2(0, 0), 2.0)

        env = Environment(
            point2(-5, 0),
            point2(5, 0),
            [circle];
            robot_radius=0.0,
            safety_margin=0.0
        )

        state = GraphBuildState()

        add_or_get_node!(
            state,
            point2(2, 0),
            :tangent;
            obstacle_index=1
        )

        add_or_get_node!(
            state,
            point2(0, 2),
            :tangent;
            obstacle_index=1
        )

        add_obstacle_arc_edges!(state, env)

        for edge in state.graph.edges
            primitive = edge.primitive

            @test primitive isa CircularArc

            @test isapprox(
                point_on_arc(primitive, 0.0),
                state.graph.nodes[edge.from].point;
                atol=1e-8
            )

            @test isapprox(
                point_on_arc(primitive, 1.0),
                state.graph.nodes[edge.to].point;
                atol=1e-8
            )
        end
    end

    @testset "Invalid tolerance is rejected" begin

        env = Environment(
            point2(-5, 0),
            point2(5, 0),
            Circle[];
            robot_radius=0.0,
            safety_margin=0.0
        )

        state = GraphBuildState()

        @test_throws ArgumentError add_obstacle_arc_edges!(
            state,
            env;
            tolerance=-1.0
        )
    end
end

