"""
    Environment

Describes the robot navigation problem.

`obstacles` contains the original physical obstacles.
`forbidden_regions` contains their inflated configuration-space versions.
"""
struct Environment
    start::Point2
    goal::Point2
    robot_radius::Float64
    safety_margin::Float64
    speed::Float64
    obstacles::Vector{Circle}
    forbidden_regions::Vector{Circle}
end



"""
    validate_obstacle_separation(regions; tolerance=1e-9)

Verify that every pair of inflated circular obstacles is
strictly separated.

Touching and overlapping circles are rejected.

Returns `true` if all pairs are separated.
Throws `ArgumentError` otherwise.
"""
function validate_obstacle_separation(
    regions::AbstractVector{<:Circle};
    tolerance::Real = 1e-9
)
    isfinite(tolerance) && tolerance >= 0 ||
        throw(ArgumentError(
            "Tolerance must be finite and nonnegative."
        ))

    for i in 1:(length(regions) - 1)
        for j in (i + 1):length(regions)

            circle1 = regions[i]
            circle2 = regions[j]

            center_distance = abs(circle1.center - circle2.center)

            minimum_distance =
                circle1.radius + circle2.radius + tolerance

            if center_distance <= minimum_distance
                throw(ArgumentError(
                    "Inflated obstacles $i and $j overlap or touch. " *
                    "Their center distance is $center_distance, " *
                    "but it must be greater than $minimum_distance."
                ))
            end
        end
    end

    return true
end





















function Environment(
    start::Point2,
    goal::Point2,
    obstacles::AbstractVector{<:Circle};
    robot_radius::Real,
    safety_margin::Real = 0.5,
    speed::Real = 1.0,
    tolerance::Real = 1e-9
)
    values = (robot_radius, safety_margin, speed, tolerance)

    all(isfinite, values) ||
        throw(ArgumentError("Environment parameters must be finite."))

    robot_radius >= 0 ||
        throw(ArgumentError("Robot radius must be nonnegative."))

    safety_margin >= 0 ||
        throw(ArgumentError("Safety margin must be nonnegative."))

    speed > 0 ||
        throw(ArgumentError("Robot speed must be positive."))

    tolerance >= 0 ||
        throw(ArgumentError("Tolerance must be nonnegative."))

    for point in (start, goal)
        (isfinite(real(point)) && isfinite(imag(point))) ||
            throw(ArgumentError("Start and goal coordinates must be finite."))
    end

    original_obstacles = collect(obstacles)

    forbidden_regions = [
        inflate_obstacle(
            obstacle,
            robot_radius;
            safety_margin = safety_margin
        )
        for obstacle in original_obstacles
    ]
     
     validate_obstacle_separation(

	forbidden_regions;
	tolerance = tolerance
      
      )    



	
    #The robot may touch a forbidden boundary, but cannot start
    # or finish inside a forbidden region.
    for (name, point) in ((:start, start), (:goal, goal))
        for region in forbidden_regions
            if abs(point - region.center) < region.radius - tolerance
                throw(ArgumentError(
                    "$name lies inside an inflated obstacle."
                ))
            end
        end
    end

    return Environment(
        start,
        goal,
        Float64(robot_radius),
        Float64(safety_margin),
        Float64(speed),
        original_obstacles,
        forbidden_regions
    )
end
