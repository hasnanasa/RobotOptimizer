
@testset "Collision detection" begin

    @testset "Straight segment collision" begin
        obstacle = Circle(point2(0, 0), 2.0)

        # Segment passes through the obstacle.
        @test !segment_clear_of_circle(
            point2(-4, 0),
            point2(4, 0),
            obstacle
        )

        # Segment passes outside the obstacle.
        @test segment_clear_of_circle(
            point2(-4, 3),
            point2(4, 3),
            obstacle
        )

        # Segment is tangent to the obstacle.
        @test segment_clear_of_circle(
            point2(-4, 2),
            point2(4, 2),
            obstacle
        )

        # Segment endpoint lies inside the obstacle.
        @test !segment_clear_of_circle(
            point2(0, 0),
            point2(4, 0),
            obstacle
        )

        # Degenerate segment.
        @test !segment_clear_of_circle(
            point2(0, 0),
            point2(0, 0),
            obstacle
        )

        @test_throws ArgumentError segment_clear_of_circle(
            point2(0, 0),
            point2(1, 1),
            obstacle;
            tolerance=-1
        )
    end

    @testset "Point-to-arc distance" begin
        circle = Circle(point2(0, 0), 2.0)

        A = point2(2, 0)
        B = point2(0, 2)

        arc = circular_arc(circle, A, B; direction=:ccw)

        # Point lies along the radial direction of the arc.
        @test distance_point_arc(point2(3, 0), arc) ≈ 1.0

        # Point projects outside the arc's angular interval.
        @test distance_point_arc(point2(-3, 0), arc) ≈ sqrt(13)

        # Point is at the center of the arc's circle.
        @test distance_point_arc(point2(0, 0), arc) ≈ 2.0

        @test point_on_directed_arc(point2(1, 1), arc)
        @test !point_on_directed_arc(point2(-1, 1), arc)
    end

    @testset "Arc collision" begin
        base = Circle(point2(0, 0), 2.0)

        arc = circular_arc(
            base,
            point2(2, 0),
            point2(0, 2);
            direction=:ccw
        )

        # Obstacle intersects the arc.
        intersecting = Circle(point2(2.5, 1), 0.7)

        @test !arc_clear_of_circle(arc, intersecting)

        # Obstacle is far away.
        distant = Circle(point2(5, 5), 1.0)

        @test arc_clear_of_circle(arc, distant)

        # Arc follows its own obstacle boundary.
        @test arc_clear_of_circle(arc, base)
    end

end
