"""
Temporary state used while constructing a geometric navigation graph.

`node_obstacle[i]` stores the index of the inflated obstacle
associated with node i.

`nothing` means that the node is not yet associated with
an obstacle.
"""
mutable struct GraphBuildState
    graph::GeometricGraph
    node_obstacle::Vector{Union{Nothing,Int}}
end

GraphBuildState() = GraphBuildState(
    GeometricGraph(),
    Union{Nothing,Int}[]
)


"""
    register_obstacle!(state, node_id, obstacle_index)

Associate a graph node with an inflated obstacle.

A node can be associated with at most one obstacle.
Registering the same association more than once is allowed.
"""
function register_obstacle!(
    state::GraphBuildState,
    node_id::Integer,
    obstacle_index::Integer
)
    1 <= node_id <= length(state.graph.nodes) ||
        throw(ArgumentError("Node does not exist."))

    obstacle_index > 0 ||
        throw(ArgumentError("Obstacle index must be positive."))

    current = state.node_obstacle[node_id]

    if current === nothing
        state.node_obstacle[node_id] = Int(obstacle_index)

    elseif current != obstacle_index
        throw(ArgumentError(
            "Node $node_id is already associated with obstacle $current."
        ))
    end

    return node_id
end


"""
    add_or_get_node!(state, point, kind;
                     obstacle_index=nothing,
                     tolerance=1e-8)

Add a graph node or reuse an existing node at approximately
the same position.

Start and goal nodes retain separate identities, even if
they occupy identical coordinates.

A tangent point coinciding with an existing terminal or
tangent node reuses that node.
"""
function add_or_get_node!(
    state::GraphBuildState,
    point::Point2,
    kind::Symbol;
    obstacle_index::Union{Nothing,Integer} = nothing,
    tolerance::Real = 1e-8
)
    # Validate inputs.
    kind in (:start, :goal, :tangent) ||
        throw(ArgumentError("Unsupported node type: $kind"))

    all(isfinite, (real(point), imag(point))) ||
        throw(ArgumentError("Node coordinates must be finite."))

    isfinite(tolerance) && tolerance >= 0 ||
        throw(ArgumentError(
            "Tolerance must be finite and nonnegative."
        ))

    if obstacle_index !== nothing
        obstacle_index > 0 ||
            throw(ArgumentError("Obstacle index must be positive."))
    end

    # Search for an existing node at this location.
    for node in state.graph.nodes

        if abs(node.point - point) <= tolerance

            # Start and goal must keep distinct identities.
            if kind in (:start, :goal)
                node.kind == kind || continue
            end

            # Reuse the existing node.
            if obstacle_index !== nothing
                register_obstacle!(
                    state,
                    node.id,
                    obstacle_index
                )
            end

            return node.id
        end
    end

    # No compatible node exists: create a new one.
    node_id = length(state.graph.nodes) + 1

    node = GraphNode(node_id, point, kind)

    add_node!(state.graph, node)

    push!(state.node_obstacle, nothing)

    if obstacle_index !== nothing
        register_obstacle!(
            state,
            node_id,
            obstacle_index
        )
    end

    return node_id
end
