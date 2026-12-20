@testset "Line segment geometry" begin
    A = point2(0, 0)
    B = point2(3, 4)

    segment = LineSegment(A, B)

    @test segment.start == A
    @test segment.finish == B
    @test segment_length(segment) ≈ 5.0

    @test_throws ArgumentError LineSegment(
        point2(Inf, 0), B
    )
end

@testset "Path construction and length" begin
    A = point2(0, 0)
    B = point2(3, 0)
    C = point2(3, 4)

    path = Path([
        LineSegment(A, B),
        LineSegment(B, C)
    ])

    @test length(path.primitives) == 2
    @test path_length(path) ≈ 7.0
    @test path_is_continuous(path)

    @test path_length(Path()) == 0.0
    @test path_is_continuous(Path())
end

@testset "Path continuity" begin
    A = point2(0, 0)
    B = point2(3, 0)
    C = point2(4, 0)

    disconnected = Path([
        LineSegment(A, B),
        LineSegment(C, point2(5, 0))
    ])

    @test !path_is_continuous(disconnected)

    almost_connected = Path([
        LineSegment(A, B),
        LineSegment(point2(3 + 1e-9, 0), C)
    ])

    @test path_is_continuous(almost_connected; tolerance=1e-8)
    @test !path_is_continuous(almost_connected; tolerance=1e-10)
end

@testset "Circular arcs inside paths" begin
    circle = Circle(point2(0, 0), 2.0)

    arc = circular_arc(
        circle,
        point2(2, 0),
        point2(0, 2);
        direction=:ccw
    )

    line = LineSegment(point2(0, 2), point2(0, 5))

    path = Path([arc, line])

    @test path_is_continuous(path)
    @test path_length(path) ≈ (pi * 2.0 / 2.0) + 3.0
end

@testset "Travel time" begin
    path = Path([
        LineSegment(point2(0, 0), point2(3, 4))
    ])

    @test travel_time(path, 1.0) ≈ 5.0
    @test travel_time(path, 2.0) ≈ 2.5

    @test_throws ArgumentError travel_time(path, 0.0)
    @test_throws ArgumentError travel_time(path, -1.0)
    @test_throws ArgumentError travel_time(path, Inf)
end
