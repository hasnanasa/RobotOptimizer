"""
    Point2

A two-dimensional point represented by ComplexF64.
"""
const Point2 = ComplexF64

"""
    point2(x, y)

Construct a 2D point from Cartesian coordinates.
"""
point2(x::Real, y::Real) = ComplexF64(x, y)
