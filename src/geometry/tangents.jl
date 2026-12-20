"""
    tangent_points(Q, circle)

Calculate the two tangent points from an external point Q
to a circle.

Returns a tuple (T1, T2).

If Q lies inside the circle, throws DomainError.
If Q lies on the circle, both tangent points are Q.
"""
function tangent_points(Q::Point2, circle::Circle)
    C = circle.center
    r = circle.radius

    direction = Q - C
    d = abs(direction)

    if d < r
        throw(DomainError(Q, "Point lies inside the circle; no real tangents exist."))
    end

    if isapprox(d, r; atol=1e-12, rtol=1e-12)
        return (Q, Q)
    end

    theta = angle(direction)
    alpha = acos(clamp(r / d, -1.0, 1.0))

    T1 = C + r * cis(theta + alpha)
    T2 = C + r * cis(theta - alpha)

    return (T1, T2)
end

"""
    tangent_error(Q, circle, T)

Measure the absolute dot product between the radius
and tangent direction.

A value close to zero indicates perpendicularity.
"""
function tangent_error(Q::Point2, circle::Circle, T::Point2)
    radius_vector = T - circle.center
    tangent_vector = Q - T

    return abs(real(conj(radius_vector) * tangent_vector))
end
