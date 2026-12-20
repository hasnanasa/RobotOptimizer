
@testset "Common tangent geometry" begin

    c1 = Circle(point2(0, 0), 2.0)
    c2 = Circle(point2(8, 0), 1.0)

    tangents = common_tangents(c1, c2)

    @test length(tangents) == 4

    external = filter(t -> t.kind == :external, tangents)
    internal = filter(t -> t.kind == :internal, tangents)

    @test length(external) == 2
    @test length(internal) == 2

    for t in tangents

        # Tangency points must lie on their respective circles.
        @test abs(t.point1 - c1.center) ≈ c1.radius
        @test abs(t.point2 - c2.center) ≈ c2.radius

        # Both radii must be perpendicular to the tangent segment.
        @test abs(real(
            conj(t.point1 - c1.center) *
            (t.point2 - t.point1)
        )) < 1e-9

        @test abs(real(
            conj(t.point2 - c2.center) *
            (t.point2 - t.point1)
        )) < 1e-9
    end

    @testset "Concentric circles" begin
        c3 = Circle(point2(0, 0), 3.0)

        @test_throws ArgumentError common_tangents(c1, c3)
    end

    @testset "No internal tangents" begin
        # One circle strictly contains the other.
        c4 = Circle(point2(1, 0), 0.5)

        result = common_tangents(c1, c4)

        @test isempty(filter(t -> t.kind == :internal, result))
    end

    @testset "External tangency at contact" begin
        c5 = Circle(point2(3, 0), 1.0)

        result = common_tangents(c1, c5)

        @test length(filter(t -> t.kind == :internal, result)) == 1
    end

end
