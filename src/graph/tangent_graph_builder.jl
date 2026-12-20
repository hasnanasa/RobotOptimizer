"""
    add_valid_tangent_edges!(state, environment, candidates;
                             tolerance=1e-8)

Add collision-free tangent segments to the geometric graph.

Each valid segment creates two directed edges.
Zero-length segments are skipped.

Returns the number of directed edges added.
"""
function add_valid_tangent_edges!(
    state::GraphBuildState,
    environment::Environment,
    candidates::AbstractVector{TangentCandidate};
    tolerance::Real = 1e-8
)
    isfinite(tolerance) && tolerance >= 0 ||
        throw(ArgumentError(
            "Tolerance must be finite and nonnegative."
        ))

    added_edges = 0

    for candidate in candidates

        # Reject candidates that collide with other obstacles.
        tangent_candidate_clear(
            candidate,
            environment;
            tolerance=tolerance
        ) || continue

        # Identify endpoint node types.
        kind1 = candidate.kind == :start ? :start :
                candidate.kind == :goal ? :goal : :tangent

        kind2 = :tangent

        # Create or reuse endpoint nodes.
        node1 = add_or_get_node!(
            state,
            candidate.point1,
            kind1;
            obstacle_index=candidate.obstacle1,
            tolerance=tolerance
        )

        node2 = add_or_get_node!(
            state,
            candidate.point2,
            kind2;
            obstacle_index=candidate.obstacle2,
            tolerance=tolerance
        )

        # A zero-length movement is not a valid graph edge.
        node1 == node2 && continue

        source = state.graph.nodes[node1]
        destination = state.graph.nodes[node2]

        # Create the geometric movement primitive.
        primitive = LineSegment(
            candidate.point1,
            candidate.point2
        )

        # Forward direction.
        forward = GraphEdge(
            source,
            destination,
            primitive;
            tolerance=tolerance
        )

        add_edge!(state.graph, forward)

        # Reverse direction.
        reverse_primitive = LineSegment(
            candidate.point2,
            candidate.point1
        )

        reverse = GraphEdge(
            destination,
            source,
            reverse_primitive;
            tolerance=tolerance
        )

        add_edge!(state.graph, reverse)

        added_edges += 2
    end

    return added_edges
end
