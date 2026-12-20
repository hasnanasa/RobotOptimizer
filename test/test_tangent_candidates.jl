@testset "TangentCandidate construction" begin

    A = point2(0, 0)
    B = point2(3, 4)

    @testset "Start candidate" begin
        candidate = TangentCandidate(
            :start, A, B, nothing, 1
        )

        @test candidate.kind == :start
        @test candidate.point1 == A
        @test candidate.point2 == B
        @test candidate.obstacle1 === nothing
        @test candidate.obstacle2 == 1
    end

    @testset "Goal candidate" begin
        candidate = TangentCandidate(
            :goal, A, B, nothing, 2
        )

        @test candidate.kind == :goal
        @test candidate.obstacle2 == 2
    end

    @testset "Common tangent candidates" begin
        external = TangentCandidate(
            :external, A, B, 1, 2
        )

        internal = TangentCandidate(
            :internal, A, B, 1, 2
        )

        @test external.kind == :external
        @test internal.kind == :internal
        @test external.obstacle1 == 1
        @test external.obstacle2 == 2
    end

    @testset "Invalid candidates" begin

        @test_throws ArgumentError TangentCandidate(
            :unknown, A, B, nothing, 1
        )

        @test_throws ArgumentError TangentCandidate(
            :start, A, B, 1, 2
        )

        @test_throws ArgumentError TangentCandidate(
            :external, A, B, nothing, 2
        )

        @test_throws ArgumentError TangentCandidate(
            :external, A, B, 1, 1
        )

        @test_throws ArgumentError TangentCandidate(
            :internal, A, B, 0, 2
        )

        @test_throws ArgumentError TangentCandidate(
            :start, A, point2(Inf, 0), nothing, 1
        )
    end
end
@testset "Tangent candidate generation" begin

    @testset "One obstacle" begin

        obstacle = Circle(point2(5, 0), 1.0)

        environment = Environment(
            point2(0, 0),
            point2(10, 0),
            [obstacle];
            robot_radius = 0.0,
            safety_margin = 0.0
        )

        candidates = generate_tangent_candidates(environment)

        start_candidates = filter(
            c -> c.kind == :start,
            candidates
        )

        goal_candidates = filter(
            c -> c.kind == :goal,
            candidates
        )

        @test length(start_candidates) == 2
        @test length(goal_candidates) == 2
        @test length(candidates) == 4

        for candidate in candidates
            @test candidate.obstacle2 == 1
            @test candidate.obstacle1 === nothing
        end
    end


    @testset "Two obstacles" begin

        obstacles = [
            Circle(point2(4, 5), 1.0),
            Circle(point2(8, 5), 1.0)
        ]

        environment = Environment(
            point2(0, 0),
            point2(12, 0),
            obstacles;
            robot_radius = 0.0,
            safety_margin = 0.0
        )

        candidates = generate_tangent_candidates(environment)

        start_candidates = filter(
            c -> c.kind == :start,
            candidates
        )

        goal_candidates = filter(
            c -> c.kind == :goal,
            candidates
        )

        external = filter(
            c -> c.kind == :external,
            candidates
        )

        internal = filter(
            c -> c.kind == :internal,
            candidates
        )

        @test length(start_candidates) == 4
        @test length(goal_candidates) == 4
        @test length(external) == 2
        @test length(internal) == 2

        @test length(candidates) == 12

        for candidate in (external..., internal...)
            @test candidate.obstacle1 == 1
            @test candidate.obstacle2 == 2
        end
    end


    @testset "Terminal on obstacle boundary" begin

        obstacle = Circle(point2(0, 0), 2.0)

        environment = Environment(
            point2(2, 0),
            point2(6, 0),
            [obstacle];
            robot_radius = 0.0,
            safety_margin = 0.0
        )

        candidates = generate_tangent_candidates(environment)

        start_candidates = filter(
            c -> c.kind == :start,
            candidates
        )

        goal_candidates = filter(
            c -> c.kind == :goal,
            candidates
        )

        @test length(start_candidates) == 1
        @test length(goal_candidates) == 2

        @test start_candidates[1].point1 ≈ point2(2, 0)
        @test start_candidates[1].point2 ≈ point2(2, 0)
    end


    @testset "No obstacles" begin

        environment = Environment(
            point2(0, 0),
            point2(10, 0),
            Circle[];
            robot_radius = 0.0,
            safety_margin = 0.0
        )

        candidates = generate_tangent_candidates(environment)

        @test isempty(candidates)
    end


    @testset "Invalid tolerance" begin

        environment = Environment(
            point2(0, 0),
            point2(10, 0),
            [Circle(point2(5, 0), 1.0)];
            robot_radius = 0.0,
            safety_margin = 0.0
        )

        @test_throws ArgumentError generate_tangent_candidates(
            environment;
            tolerance = -1.0
        )

        @test_throws ArgumentError generate_tangent_candidates(
            environment;
            tolerance = Inf
        )
    end

end
