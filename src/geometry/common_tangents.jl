
"""
A common tangent segment between two circles.

kind: :external or :internal
point1: tangent point on the first circle
point2: tangent point on the second circle
"""
struct TangentSegment
    kind::Symbol
    point1::Point2
    point2::Point2
end

"""
    common_tangents(circle1, circle2)

Calculate all real common tangent segments between two circles.

Returns a vector of TangentSegment objects.

Concentric circles have no unique common tangent lines.
"""
function common_tangents(
    circle1::Circle,
    circle2::Circle
)
    O1 = circle1.center
    O2 = circle2.center

    r1 = circle1.radius
    r2 = circle2.radius

    v = O2 - O1
    d2 = abs2(v)

    d2 > 1e-24 ||
        throw(ArgumentError("Concentric circles have no unique common tangents."))

    results = TangentSegment[]

    # s = +1: external tangents
    # s = -1: internal tangents
    for s in (1.0, -1.0)

        k = r1 - s * r2
        h2 = d2 - k^2

        tolerance = 1e-12 * max(d2, k^2, 1.0)

        if h2 < -tolerance
            continue
        end

        h = sqrt(max(h2, 0.0))

        # Avoid duplicate solutions when h == 0.
        signs = h <= 1e-12 ? (1.0,) : (1.0, -1.0)

        for sign in signs

            n = (k * v + sign * h * im * v) / d2

            T1 = O1 + r1 * n
            T2 = O2 + s * r2 * n

            kind = s == 1.0 ? :external : :internal

            push!(
                results,
                TangentSegment(kind, T1, T2)
            )
        end
    end

    return results
end
