
@testset "Circular arc geometry" begin

    circle = Circle(point2(0, 0), 2.0)

    A = point2(2, 0)
    B = point2(0, 2)

    @testset "Counterclockwise arc" begin
        arc = circular_arc(circle, A, B; direction=:ccw)

        @test arc.sweep ≈ π / 2
        @test arc_length(arc) ≈ π

        @test point_on_arc(arc, 0.0) ≈ A
        @test point_on_arc(arc, 1.0) ≈ B

        midpoint = point_on_arc(arc, 0.5)

        @test abs(midpoint) ≈ 2.0
        @test real(midpoint) ≈ sqrt(2)
        @test imag(midpoint) ≈ sqrt(2)
    end

    @testset "Clockwise arc" begin
        arc = circular_arc(circle, A, B; direction=:cw)

        @test arc.sweep ≈ -3π / 2
        @test arc_length(arc) ≈ 3π

        @test point_on_arc(arc, 0.0) ≈ A
        @test point_on_arc(arc, 1.0) ≈ B
    end

    @testset "Half circle" begin
        C = point2(-2, 0)

        arc = circular_arc(circle, A, C; direction=:ccw)

        @test arc.sweep ≈ π
        @test arc_length(arc) ≈ 2π
    end

    @testset "Invalid inputs" begin
        invalid_point = point2(3, 0)

        @test_throws ArgumentError circular_arc(
            circle, invalid_point, B
        )

        @test_throws ArgumentError circular_arc(
            circle, A, B; direction=:invalid
        )

        arc = circular_arc(circle, A, B)

        @test_throws DomainError point_on_arc(arc, 1.5)
    end
end
