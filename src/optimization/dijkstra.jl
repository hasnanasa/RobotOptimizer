
"""
    ShortestPathResult

Result of a shortest-path search.

- `found`: whether a route exists.
- `path`: reconstructed geometric path, or `nothing`.
- `total_distance`: total geometric distance.
- `node_ids`: ordered node IDs.
- `edge_ids`: ordered edge IDs.
"""
struct ShortestPathResult
    found::Bool
    path::Union{Nothing, Path}
    total_distance::Float64
    node_ids::Vector{Int}
    edge_ids::Vector{Int}
end


"""
    shortest_path(graph, start_id, goal_id)

Find the minimum-weight path using Dijkstra's algorithm.

The returned Path preserves the original LineSegment and CircularArc
primitives stored in the graph edges.

If the start and goal nodes occupy exactly the same coordinates,
the shortest path has zero distance, even if they have different IDs.
"""
function shortest_path(
    graph::GeometricGraph,
    start_id::Integer,
    goal_id::Integer
)
    n = length(graph.nodes)

    1 <= start_id <= n ||
        throw(ArgumentError("Invalid start node ID."))

    1 <= goal_id <= n ||
        throw(ArgumentError("Invalid goal node ID."))

    start = Int(start_id)
    goal = Int(goal_id)

    # Start and goal are the same graph node.
    if start == goal
        return ShortestPathResult(
            true,
            Path(),
            0.0,
            [start],
            Int[]
        )
    end

    # Different graph nodes can represent the same physical position.
    if graph.nodes[start].point == graph.nodes[goal].point
        return ShortestPathResult(
            true,
            Path(),
            0.0,
            [start, goal],
            Int[]
        )
    end

    distances = fill(Inf, n)
    predecessor_edges = fill(0, n)
    visited = falses(n)

    distances[start] = 0.0

    queue = PriorityQueue{Int, Float64}()
    enqueue!(queue, start, 0.0)

    while !isempty(queue)
        current, current_distance = dequeue_pair!(queue)

        visited[current] && continue

        visited[current] = true

        current == goal && break

        for edge_id in graph.adjacency[current]
            edge = graph.edges[edge_id]
            next_node = edge.to

            visited[next_node] && continue

            candidate_distance =
                current_distance + edge.weight

            if candidate_distance < distances[next_node]
                distances[next_node] = candidate_distance
                predecessor_edges[next_node] = edge_id
                queue[next_node] = candidate_distance
            end
        end
    end

    # No route exists.
    if !isfinite(distances[goal])
        return ShortestPathResult(
            false,
            nothing,
            Inf,
            Int[],
            Int[]
        )
    end

    # Reconstruct the route from goal to start.
    reversed_edges = Int[]
    current = goal

    while current != start
        edge_id = predecessor_edges[current]

        if edge_id == 0
            error("Path reconstruction failed: missing predecessor.")
        end

        push!(reversed_edges, edge_id)
        current = graph.edges[edge_id].from
    end

    edge_ids = reverse(reversed_edges)

    node_ids = Int[start]

    for edge_id in edge_ids
        push!(node_ids, graph.edges[edge_id].to)
    end

    primitives = PathPrimitive[
        graph.edges[edge_id].primitive
        for edge_id in edge_ids
    ]

    path = Path(primitives)

    return ShortestPathResult(
        true,
        path,
        distances[goal],
        node_ids,
        edge_ids
    )
end
