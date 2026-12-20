"""
    point_distance(A, B)

Calculate the Euclidean distance between two points.
"""
point_distance(A::Point2, B::Point2) = abs(B - A)

"""
    closest_point_on_segment(P, A, B)

Find the closest point to P on the closed segment AB.

Handles degenerate segments where A == B.
"""
function closest_point_on_segment(
    P::Point2,
    A::Point2,
    B::Point2
)
    direction = B - A

    if iszero(direction)
        return A
    end

    t = real(conj(direction) * (P - A)) / abs2(direction)
    t = clamp(t, 0.0, 1.0)

    return A + t * direction
end

"""
    distance_point_segment(P, A, B)

Calculate the minimum Euclidean distance from point P
to the line segment AB.
"""
function distance_point_segment(
    P::Point2,
    A::Point2,
    B::Point2
)
    Q = closest_point_on_segment(P, A, B)
    return point_distance(P, Q)
end
