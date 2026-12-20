"""
A directed geometric graph for robot navigation.

`adjacency[i]` stores the indices of all outgoing edges
whose source node has ID `i`.
"""
mutable struct GeometricGraph
    nodes::Vector{GraphNode}
    edges::Vector{GraphEdge}
    adjacency::Vector{Vector{Int}}
end

GeometricGraph() = GeometricGraph(
    GraphNode[],
    GraphEdge[],
    Vector{Vector{Int}}()
)

"""
    add_node!(graph, node)

Add a node to the graph.

Node IDs must be consecutive, starting at 1, so that
they correspond directly to positions in the adjacency list.
"""
function add_node!(graph::GeometricGraph, node::GraphNode)
    expected_id = length(graph.nodes) + 1

    node.id == expected_id ||
        throw(ArgumentError(
            "Expected node ID $expected_id, received $(node.id)."
        ))

    push!(graph.nodes, node)
    push!(graph.adjacency, Int[])

    return node.id
end

"""
    add_edge!(graph, edge)

Add a directed edge to the graph.

Both endpoint nodes must already exist. The edge's stored
source and destination IDs must match those graph nodes.
"""
function add_edge!(graph::GeometricGraph, edge::GraphEdge)
    1 <= edge.from <= length(graph.nodes) ||
        throw(ArgumentError("Edge source node does not exist."))

    1 <= edge.to <= length(graph.nodes) ||
        throw(ArgumentError("Edge destination node does not exist."))

    source = graph.nodes[edge.from]
    destination = graph.nodes[edge.to]

    tolerance = 1e-8

    if abs(segment_start(edge.primitive) - source.point) > tolerance
        throw(ArgumentError(
            "Edge primitive does not match its graph source node."
        ))
    end

    if abs(segment_end(edge.primitive) - destination.point) > tolerance
        throw(ArgumentError(
            "Edge primitive does not match its graph destination node."
        ))
    end

    push!(graph.edges, edge)
    edge_index = length(graph.edges)

    push!(graph.adjacency[edge.from], edge_index)

    return edge_index
end

"""
    outgoing_edges(graph, node_id)

Return the outgoing GraphEdge objects for a node.
"""
function outgoing_edges(graph::GeometricGraph, node_id::Integer)
    1 <= node_id <= length(graph.nodes) ||
        throw(ArgumentError("Node does not exist."))

    return [
        graph.edges[index]
        for index in graph.adjacency[node_id]
    ]
end

"""
    graph_statistics(graph)

Return basic graph-size information.
"""
function graph_statistics(graph::GeometricGraph)
    return (
        node_count = length(graph.nodes),
        edge_count = length(graph.edges),
        adjacency_count = length(graph.adjacency)
    )
end

