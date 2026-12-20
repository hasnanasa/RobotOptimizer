"""
    add_obstacle_arc_edges!(state, environment; tolerance=1e-8)

Connect consecutive contact nodes along each inflated obstacle
using collision-free circular arcs.

Each valid arc is added in both directions.

Returns the number of directed edges added.
"""
function add_obstacle_arc_edges!(
    state::GraphBuildState,
    environment::Environment;
    tolerance::Real = 1e-8
)
    isfinite(tolerance) && tolerance >= 0 ||
        throw(ArgumentError(
            "Tolerance must be finite and nonnegative."
        ))

    length(state.node_obstacle) == length(state.graph.nodes) ||
        throw(ArgumentError(
            "Graph nodes and obstacle associations are inconsistent."
        ))

    added_edges = 0
    obstacles = environment.forbidden_regions

    for (obstacle_index, circle) in enumerate(obstacles)

        # Collect nodes associated with this obstacle.
        node_ids = [
            node.id
            for node in state.graph.nodes
            if state.node_obstacle[node.id] == obstacle_index
        ]

        # At least two distinct contact nodes are required.
        length(node_ids) >= 2 || continue

        # Verify that every associated node lies on the circle.
        for node_id in node_ids
            point = state.graph.nodes[node_id].point

            abs(abs(point - circle.center) - circle.radius) <=
                tolerance * max(circle.radius, 1.0) ||
                throw(ArgumentError(
                    "Node $node_id does not lie on its associated obstacle."
                ))
        end

        # Sort contact nodes by their polar angle.
        sort!(
            node_ids;
            by = node_id -> angle(
                state.graph.nodes[node_id].point - circle.center
            )
        )

        number_of_nodes = length(node_ids)

        # Connect consecutive nodes, including the wraparound pair.
        for i in 1:number_of_nodes

            next_i = mod1(i + 1, number_of_nodes)

            from_id = node_ids[i]
            to_id = node_ids[next_i]

            from_node = state.graph.nodes[from_id]
            to_node = state.graph.nodes[to_id]

            # Counterclockwise arc.
            arc = circular_arc(
                circle,
                from_node.point,
                to_node.point;
                direction=:ccw,
                tolerance=tolerance
            )

            # Ignore numerically negligible arcs.
            arc_length(arc) <= tolerance && continue

            # Check against every other inflated obstacle.
            is_clear = all(
                arc_clear_of_circle(
                    arc,
                    other_circle;
                    tolerance=tolerance
                )
                for (j, other_circle) in enumerate(obstacles)
                if j != obstacle_index
            )

            is_clear || continue

            # Add counterclockwise edge.
            add_edge!(
                state.graph,
                GraphEdge(
                    from_node,
                    to_node,
                    arc;
                    tolerance=tolerance
                )
            )

            # Add the reverse clockwise edge.
            reverse_arc = circular_arc(
                circle,
                to_node.point,
                from_node.point;
                direction=:cw,
                tolerance=tolerance
            )

            add_edge!(
                state.graph,
                GraphEdge(
                    to_node,
                    from_node,
                    reverse_arc;
                    tolerance=tolerance
                )
            )

            added_edges += 2
        end
    end

    return added_edges
end
