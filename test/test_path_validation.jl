@testset "Valid path validation" begin
    start = point2(0, 0)
    goal = point2(10, 0)

    obstacle = Circle(point2(5, 5), 1.0)

    env = Environment(
        start, goal, [obstacle];
        robot_radius = 0.5
    )

    path = Path([
        LineSegment(start, goal)
    ])

    result = validate_path(path, env)

    @test result.valid
    @test result.reason == :valid
    @test result.primitive_index === nothing
    @test result.obstacle_index === nothing
end

@testset "Collision detection in path validation" begin
    start = point2(0, 0)
    goal = point2(10, 0)

    obstacle = Circle(point2(5, 0), 1.0)

    env = Environment(
        start, goal, [obstacle];
        robot_radius = 0.5
    )

    path = Path([
        LineSegment(start, goal)
    ])

    result = validate_path(path, env)

    @test !result.valid
    @test result.reason == :collision
    @test result.primitive_index == 1
    @test result.obstacle_index == 1
end

@testset "Start and goal validation" begin
    start = point2(0, 0)
    goal = point2(10, 0)

    env = Environment(
        start, goal, Circle[];
        robot_radius = 0.5
    )

    wrong_start_path = Path([
        LineSegment(point2(1, 0), goal)
    ])

    wrong_goal_path = Path([
        LineSegment(start, point2(9, 0))
    ])

    result_start = validate_path(wrong_start_path, env)
    result_goal = validate_path(wrong_goal_path, env)

    @test !result_start.valid
    @test result_start.reason == :incorrect_start

    @test !result_goal.valid
    @test result_goal.reason == :incorrect_goal
end

@testset "Disconnected path validation" begin
    start = point2(0, 0)
    goal = point2(10, 0)

    env = Environment(
        start, goal, Circle[];
        robot_radius = 0.5
    )

    path = Path([
        LineSegment(start, point2(4, 0)),
        LineSegment(point2(5, 0), goal)
    ])

    result = validate_path(path, env)

    @test !result.valid
    @test result.reason == :disconnected_primitives
    @test result.primitive_index == 1
end

@testset "Circular arc collision validation" begin
    start = point2(2, 0)
    goal = point2(0, 2)

    # This obstacle is close enough to intersect the quarter-circle arc.
    obstacle = Circle(point2(2, 2), 0.5)

    env = Environment(
        start, goal, [obstacle];
        robot_radius = 0.0,
        safety_margin = 0.5
    )

    circle = Circle(point2(0, 0), 2.0)

    arc = circular_arc(
        circle,
        start,
        goal;
        direction = :ccw
    )

    path = Path([arc])

    result = validate_path(path, env)

    @test !result.valid
    @test result.reason == :collision
    @test result.primitive_index == 1
    @test result.obstacle_index == 1
end

@testset "Empty path validation" begin
    point = point2(3, 3)

    same_point_env = Environment(
        point, point, Circle[];
        robot_radius = 0.5
    )

    result = validate_path(Path(), same_point_env)

    @test result.valid
    @test result.reason == :valid

    different_point_env = Environment(
        point2(0, 0), point2(10, 0), Circle[];
        robot_radius = 0.5
    )

    result = validate_path(Path(), different_point_env)

    @test !result.valid
    @test result.reason == :empty_path
end

@testset "Invalid validation tolerance" begin
    env = Environment(
        point2(0, 0),
        point2(10, 0),
        Circle[];
        robot_radius = 0.5
    )

    path = Path([
        LineSegment(point2(0, 0), point2(10, 0))
    ])

    @test_throws ArgumentError validate_path(path, env; tolerance = -1.0)
    @test_throws ArgumentError validate_path(path, env; tolerance = Inf)
end
