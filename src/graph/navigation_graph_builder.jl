"""
    build_navigation_graph(environment; tolerance=1e-8)

Construct the geometric navigation graph.

The construction includes:
1. Start and goal nodes.
2. A direct start-to-goal connection if collision-free.
3. Collision-free tangent edges.
4. Collision-free obstacle-boundary arcs.

Returns a GraphBuildState containing the completed graph
and its obstacle associations.
"""
function build_navigation_graph(
    environment::Environment;
    tolerance::Real = 1e-8
)
    isfinite(tolerance) && tolerance >= 0 ||
        throw(ArgumentError(
            "Tolerance must be finite and nonnegative."
        ))

    state = GraphBuildState()

    # 1. Always create the terminal nodes.
    start_id = add_or_get_node!(
        state,
        environment.start,
        :start;
        tolerance=tolerance
    )

    goal_id = add_or_get_node!(
        state,
        environment.goal,
        :goal;
        tolerance=tolerance
    )

    # 2. Add the direct connection if it is collision-free.
    direct_length = abs(environment.goal - environment.start)

    if direct_length > tolerance

        direct_is_clear = all(
            segment_clear_of_circle(
                environment.start,
                environment.goal,
                obstacle;
                tolerance=tolerance
            )
            for obstacle in environment.forbidden_regions
        )

        if direct_is_clear
            start_node = state.graph.nodes[start_id]
            goal_node = state.graph.nodes[goal_id]

            forward_segment = LineSegment(
                environment.start,
                environment.goal
            )

            reverse_segment = LineSegment(
                environment.goal,
                environment.start
            )

            add_edge!(
                state.graph,
                GraphEdge(
                    start_node,
                    goal_node,
                    forward_segment;
                    tolerance=tolerance
                )
            )

            add_edge!(
                state.graph,
                GraphEdge(
                    goal_node,
                    start_node,
                    reverse_segment;
                    tolerance=tolerance
                )
            )
        end
    end

    # 3. Generate and add valid tangent edges.
    candidates = generate_tangent_candidates(
        environment;
        tolerance=tolerance
    )

    add_valid_tangent_edges!(
        state,
        environment,
        candidates;
        tolerance=tolerance
    )

    # 4. Connect contact points using obstacle-boundary arcs.
    add_obstacle_arc_edges!(
        state,
        environment;
        tolerance=tolerance
    )

    return state
end
