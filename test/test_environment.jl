@testset "Environment construction" begin

    start = point2(0, 0)
    goal = point2(10, 0)

    obstacles = [
        Circle(point2(5, 3), 1.0),
        Circle(point2(10, 6), 2.0)
    ]

    env = Environment(
        start,
        goal,
        obstacles;
        robot_radius = 0.5,
        safety_margin = 0.5,
        speed = 2.0
    )

    @test env.start == start
    @test env.goal == goal
    @test env.robot_radius == 0.5
    @test env.safety_margin == 0.5
    @test env.speed == 2.0

    @test length(env.obstacles) == 2
    @test length(env.forbidden_regions) == 2

    # Inflated radii: original + robot + safety margin.
    @test env.forbidden_regions[1].radius ≈ 2.0
    @test env.forbidden_regions[2].radius ≈ 3.0

    # Inflation must preserve obstacle centres.
    @test env.forbidden_regions[1].center == obstacles[1].center
    @test env.forbidden_regions[2].center == obstacles[2].center
end

@testset "Environment validation" begin

    obstacle = Circle(point2(5, 0), 1.0)

    # Start and goal outside the inflated obstacle.
    @test_nowarn Environment(
        point2(0, 0),
        point2(10, 0),
        [obstacle];
        robot_radius = 0.5
    )

    # Start inside the inflated obstacle.
    @test_throws ArgumentError Environment(
        point2(5, 0),
        point2(10, 0),
        [obstacle];
        robot_radius = 0.5
    )

    # Goal inside the inflated obstacle.
    @test_throws ArgumentError Environment(
        point2(0, 0),
        point2(5, 0),
        [obstacle];
        robot_radius = 0.5
    )

    # Invalid robot parameters.
    @test_throws ArgumentError Environment(
        point2(0, 0), point2(10, 0), [obstacle];
        robot_radius = -1.0
    )

    @test_throws ArgumentError Environment(
        point2(0, 0), point2(10, 0), [obstacle];
        robot_radius = 0.5,
        speed = 0.0
    )

    @test_throws ArgumentError Environment(
        point2(0, 0), point2(10, 0), [obstacle];
        robot_radius = 0.5,
        safety_margin = -0.1
    )
end

@testset "Boundary contact is allowed" begin

    obstacle = Circle(point2(5, 0), 1.0)

    # Inflated radius = 1.0 + 0.5 + 0.5 = 2.0.
    # The start is exactly on the inflated boundary.
    @test_nowarn Environment(
        point2(3, 0),
        point2(10, 0),
        [obstacle];
        robot_radius = 0.5,
        safety_margin = 0.5
    )
end


@testset "Inflated obstacle separation" begin

    # Two separated circles.
    separated = [
        Circle(point2(0, 0), 2.0),
        Circle(point2(5, 0), 2.0)
    ]

    @test validate_obstacle_separation(separated)

    # No obstacles.
    @test validate_obstacle_separation(Circle[])

    # Only one obstacle.
    @test validate_obstacle_separation([
        Circle(point2(0, 0), 2.0)
    ])

    # Two touching circles.
    touching = [
        Circle(point2(0, 0), 2.0),
        Circle(point2(4, 0), 2.0)
    ]

    @test_throws ArgumentError validate_obstacle_separation(touching)

    # Two overlapping circles.
    overlapping = [
        Circle(point2(0, 0), 2.0),
        Circle(point2(3, 0), 2.0)
    ]

    @test_throws ArgumentError validate_obstacle_separation(overlapping)

    # Invalid tolerance.
    @test_throws ArgumentError validate_obstacle_separation(
        separated;
        tolerance = -1.0
    )

    @test_throws ArgumentError validate_obstacle_separation(
        separated;
        tolerance = Inf
    )
end

@testset "Environment rejects overlapping inflated obstacles" begin

    # Original obstacles are separated by 3 units.
    obstacles = [
        Circle(point2(0, 0), 1.0),
        Circle(point2(3, 0), 1.0)
    ]

    # After inflation, both radii become 2.
    # The inflated circles overlap.
    @test_throws ArgumentError Environment(
        point2(-10, 0),
        point2(10, 0),
        obstacles;
        robot_radius = 0.5,
        safety_margin = 0.5
    )
end
