"""
A geometric node in the robot navigation graph.
"""
struct GraphNode
    id::Int
    point::Point2
    kind::Symbol

    function GraphNode(id::Integer, point::Point2, kind::Symbol)
        id > 0 || throw(ArgumentError("Node ID must be positive."))

        all(isfinite, (real(point), imag(point))) ||
            throw(ArgumentError("Node coordinates must be finite."))

        kind in (:start, :goal, :tangent) ||
            throw(ArgumentError("Unsupported node type: $kind"))

        new(Int(id), point, kind)
    end
end
