@testset "RobotOptimizer geometry foundation" begin

    @testset "Point representation" begin
        A = point2(3, 4)

        @test A isa Point2
        @test real(A) == 3.0
        @test imag(A) == 4.0
    end

    @testset "Circle construction" begin
        obstacle = Circle(point2(2, 3), 5.0)

        @test obstacle.center == point2(2, 3)
        @test obstacle.radius == 5.0

        @test_throws ArgumentError Circle(point2(0, 0), 0)
        @test_throws ArgumentError Circle(point2(0, 0), -2)
    end

    @testset "Obstacle inflation" begin
        obstacle = Circle(point2(0, 0), 5.0)

        inflated = inflate_obstacle(
            obstacle,
            2.0;
            safety_margin = 0.5
        )

        @test inflated.center == obstacle.center
        @test inflated.radius ≈ 7.5

        @test_throws ArgumentError inflate_obstacle(obstacle, -1)
    end

    @testset "Euclidean distance" begin
        A = point2(0, 0)
        B = point2(3, 4)

        @test point_distance(A, B) ≈ 5.0
    end

    @testset "Closest point on segment" begin
        A = point2(0, 0)
        B = point2(4, 0)
        P = point2(2, 3)

        Q = closest_point_on_segment(P, A, B)

        @test Q ≈ point2(2, 0)
        @test distance_point_segment(P, A, B) ≈ 3.0
    end

    @testset "Segment boundary cases" begin
        A = point2(0, 0)
        B = point2(4, 0)

        # Projection falls before the segment.
        P1 = point2(-2, 3)
        @test closest_point_on_segment(P1, A, B) ≈ A

        # Projection falls after the segment.
        P2 = point2(6, 3)
        @test closest_point_on_segment(P2, A, B) ≈ B

        # Degenerate segment.
        P3 = point2(1, 2)
        @test closest_point_on_segment(P3, A, A) ≈ A
        @test distance_point_segment(P3, A, A) ≈ sqrt(5)
    end
end
@testset "Tangent geometry" begin

    circle = Circle(point2(0, 0), 3.0)
    Q = point2(5, 0)

    T1, T2 = tangent_points(Q, circle)

    @test abs(T1 - circle.center) ≈ 3.0
    @test abs(T2 - circle.center) ≈ 3.0

    @test tangent_error(Q, circle, T1) < 1e-10
    @test tangent_error(Q, circle, T2) < 1e-10

    @test T1 != T2

    @testset "Point on circle" begin
        Q = point2(3, 0)
        T1, T2 = tangent_points(Q, circle)

        @test T1 ≈ Q
        @test T2 ≈ Q
    end

    @testset "Point inside circle" begin
        Q = point2(1, 0)

        @test_throws DomainError tangent_points(Q, circle)
    end
end
