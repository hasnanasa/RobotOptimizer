
"""
    CircularArc

Represent a directed circular arc.
"""
struct CircularArc
    center::Point2
    radius::Float64
    start_angle::Float64
    sweep::Float64

    function CircularArc(
        center::Point2,
        radius::Real,
        start_angle::Real,
        sweep::Real
    )
        radius > 0 ||
            throw(ArgumentError("Arc radius must be positive."))

        all(isfinite, (radius, start_angle, sweep)) ||
            throw(ArgumentError("Arc parameters must be finite."))

        abs(sweep) <= 2π + 1e-12 ||
            throw(ArgumentError("Arc sweep cannot exceed 2π."))

        new(center, Float64(radius), Float64(start_angle), Float64(sweep))
    end
end

function circular_arc(
    circle::Circle,
    start::Point2,
    finish::Point2;
    direction::Symbol = :ccw,
    tolerance::Real = 1e-8
)
    tolerance >= 0 && isfinite(tolerance) ||
        throw(ArgumentError("Tolerance must be finite and nonnegative."))

    direction in (:ccw, :cw) ||
        throw(ArgumentError("Direction must be :ccw or :cw."))

    C = circle.center
    r = circle.radius

    if abs(abs(start - C) - r) > tolerance * max(r, 1.0)
        throw(ArgumentError("Starting point is not on the circle."))
    end

    if abs(abs(finish - C) - r) > tolerance * max(r, 1.0)
        throw(ArgumentError("Ending point is not on the circle."))
    end

    theta1 = angle(start - C)
    theta2 = angle(finish - C)

    sweep = direction == :ccw ?
        mod(theta2 - theta1, 2π) :
        -mod(theta1 - theta2, 2π)

    return CircularArc(C, r, theta1, sweep)
end

arc_length(arc::CircularArc) = arc.radius * abs(arc.sweep)

function point_on_arc(arc::CircularArc, t::Real)
    0.0 <= t <= 1.0 ||
        throw(DomainError(t, "Arc parameter must be between 0 and 1."))

    theta = arc.start_angle + Float64(t) * arc.sweep

    return arc.center + arc.radius * cis(theta)
end

