@testset "Tangent candidate validation" begin

    @testset "Clear candidate" begin
        obstacles = [
            Circle(point2(5, 5), 1.0)
        ]

        env = Environment(
            point2(0, 0),
            point2(10, 0),
            obstacles;
            robot_radius=0.0,
            safety_margin=0.0
        )

        candidate = TangentCandidate(
            :start,
            point2(0, 0),
            point2(5, 4),
            nothing,
            1
        )

        @test tangent_candidate_clear(candidate, env)
    end

    @testset "Candidate blocked by another obstacle" begin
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

        candidate = TangentCandidate(
            :start,
            point2(0, 0),
            point2(5, 4),
            nothing,
            1
        )

        @test !tangent_candidate_clear(candidate, env)
    end

    @testset "Associated obstacle is ignored" begin
        obstacles = [
            Circle(point2(5, 0), 1.0)
        ]

        env = Environment(
            point2(0, 0),
            point2(10, 0),
            obstacles;
            robot_radius=0.0,
            safety_margin=0.0
        )

        candidate = TangentCandidate(
            :start,
            point2(0, 0),
            point2(5, 1),
            nothing,
            1
        )

        @test tangent_candidate_clear(candidate, env)
    end

    @testset "Invalid obstacle index" begin
        env = Environment(
            point2(0, 0),
            point2(10, 0),
            Circle[];
            robot_radius=0.0,
            safety_margin=0.0
        )

        candidate = TangentCandidate(
            :start,
            point2(0, 0),
            point2(5, 1),
            nothing,
            1
        )

        @test_throws ArgumentError tangent_candidate_clear(
            candidate,
            env
        )
    end

    @testset "Invalid tolerance" begin
        env = Environment(
            point2(0, 0),
            point2(10, 0),
            Circle[];
            robot_radius=0.0,
            safety_margin=0.0
        )

        candidate = TangentCandidate(
            :start,
            point2(0, 0),
            point2(5, 1),
            nothing,
            1
        )

        @test_throws ArgumentError tangent_candidate_clear(
            candidate,
            env;
            tolerance=-1.0
        )
    end
end
