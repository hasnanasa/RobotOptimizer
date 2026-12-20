
"""
    segment_clear_of_circle(A, B, circle; tolerance=1e-9)

Check whether the segment AB stays outside the interior
of a circular obstacle.

Boundary contact is permitted.
"""
function segment_clear_of_circle(
    A::Point2,
    B::Point2,
    circle::Circle;
    tolerance::Real = 1e-9
)
    tolerance >= 0 && isfinite(tolerance) ||
        throw(ArgumentError("Tolerance must be finite and nonnegative."))

    d = distance_point_segment(circle.center, A, B)

    return d >= circle.radius - tolerance
end

"""
    point_on_directed_arc(P, arc; angular_tolerance=1e-10)

Determine whether the radial projection of P onto the
arc's supporting circle lies within the directed arc.
"""
function point_on_directed_arc(
    P::Point2,
    arc::CircularArc;
    angular_tolerance::Real = 1e-10
)
    angular_tolerance >= 0 && isfinite(angular_tolerance) ||
        throw(ArgumentError("Angular tolerance must be finite and nonnegative."))

    arc.sweep == 0 && return false

    direction = P - arc.center

    iszero(direction) && return false

    theta = angle(direction)

    if arc.sweep > 0
        delta = mod(theta - arc.start_angle, 2π)
    else
        delta = mod(arc.start_angle - theta, 2π)
    end

    return delta <= abs(arc.sweep) + angular_tolerance
end

"""
    distance_point_arc(P, arc)

Calculate the minimum Euclidean distance between
a point and a circular arc.
"""
function distance_point_arc(
    P::Point2,
    arc::CircularArc
)
    A = point_on_arc(arc, 0.0)
    B = point_on_arc(arc, 1.0)

    radial_distance = abs(P - arc.center)

    if iszero(arc.sweep)
        return point_distance(P, A)
    end

    if point_on_directed_arc(P, arc)
        return abs(radial_distance - arc.radius)
    end

    return min(
        point_distance(P, A),
        point_distance(P, B)
    )
end

"""
    arc_clear_of_circle(arc, circle; tolerance=1e-9)

Check whether a circular arc stays outside the interior
of a circular obstacle.

Boundary contact is permitted.
"""
function arc_clear_of_circle(
    arc::CircularArc,
    circle::Circle;
    tolerance::Real = 1e-9
)
    tolerance >= 0 && isfinite(tolerance) ||
        throw(ArgumentError("Tolerance must be finite and nonnegative."))

    d = distance_point_arc(circle.center, arc)

    return d >= circle.radius - tolerance
end
