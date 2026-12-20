"""
A directed geometric edge connecting two graph nodes.

The edge preserves the actual movement primitive and derives
its weight from the primitive's geometric length.
"""
struct GraphEdge
    from::Int
    to::Int
    primitive::PathPrimitive
    weight::Float64

    function GraphEdge(
        from::GraphNode,
        to::GraphNode,
        primitive::PathPrimitive;
        tolerance::Real = 1e-8
    )
        isfinite(tolerance) && tolerance >= 0 ||
            throw(ArgumentError("Tolerance must be finite and nonnegative."))

        # The movement must begin at the source node.
        if abs(segment_start(primitive) - from.point) > tolerance
            throw(ArgumentError(
                "Primitive does not begin at the source node."
            ))
        end

        # The movement must finish at the destination node.
        if abs(segment_end(primitive) - to.point) > tolerance
            throw(ArgumentError(
                "Primitive does not end at the destination node."
            ))
        end

        weight = segment_length(primitive)

        isfinite(weight) && weight >= 0 ||
            throw(ArgumentError("Edge weight must be finite and nonnegative."))

        new(from.id, to.id, primitive, Float64(weight))
    end
end

