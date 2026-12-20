"""
    Circle(center, radius)

Represent a circular obstacle or boundary.
The radius must be strictly positive.
"""
struct Circle
    center::Point2
    radius::Float64

    function Circle(center::Complex, radius::Real)
        radius > 0 || throw(ArgumentError("Circle radius must be positive."))
        isfinite(radius) || throw(ArgumentError("Circle radius must be finite."))
        isfinite(real(center)) && isfinite(imag(center)) ||
            throw(ArgumentError("Circle center must have finite coordinates."))

        new(ComplexF64(center), Float64(radius))
    end
end

"""
    inflate_obstacle(obstacle, robot_radius; safety_margin=0.5)

Expand an obstacle to account for the robot's physical radius
and an additional safety margin.

All distances use the same units.
"""
function inflate_obstacle(
    obstacle::Circle,
    robot_radius::Real;
    safety_margin::Real = 0.5
)
    robot_radius >= 0 ||
        throw(ArgumentError("Robot radius cannot be negative."))

    safety_margin >= 0 ||
        throw(ArgumentError("Safety margin cannot be negative."))

    isfinite(robot_radius) && isfinite(safety_margin) ||
        throw(ArgumentError("Radii and safety margin must be finite."))

    inflated_radius = obstacle.radius + robot_radius + safety_margin

    return Circle(obstacle.center, inflated_radius)
end
