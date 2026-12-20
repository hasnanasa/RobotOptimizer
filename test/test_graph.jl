@testset "Geometric graph initialization" begin
    graph = GeometricGraph()

    @test isempty(graph.nodes)
    @test isempty(graph.edges)
    @test isempty(graph.adjacency)

    stats = graph_statistics(graph)

    @test stats.node_count == 0
    @test stats.edge_count == 0
    @test stats.adjacency_count == 0
end

@testset "Adding graph nodes" begin
    graph = GeometricGraph()

    node1 = GraphNode(1, point2(0, 0), :start)
    node2 = GraphNode(2, point2(5, 0), :goal)

    @test add_node!(graph, node1) == 1
    @test add_node!(graph, node2) == 2

    @test length(graph.nodes) == 2
    @test length(graph.adjacency) == 2
    @test graph.adjacency == [Int[], Int[]]

    @test_throws ArgumentError add_node!(
        graph,
        GraphNode(4, point2(10, 0), :tangent)
    )
end

@testset "Adding directed graph edges" begin
    graph = GeometricGraph()

    A = point2(0, 0)
    B = point2(5, 0)
    C = point2(5, 5)

    node1 = GraphNode(1, A, :start)
    node2 = GraphNode(2, B, :tangent)
    node3 = GraphNode(3, C, :goal)

    add_node!(graph, node1)
    add_node!(graph, node2)
    add_node!(graph, node3)

    edge1 = GraphEdge(
        node1, node2,
        LineSegment(A, B)
    )

    edge2 = GraphEdge(
        node2, node3,
        LineSegment(B, C)
    )

    @test add_edge!(graph, edge1) == 1
    @test add_edge!(graph, edge2) == 2

    @test length(graph.edges) == 2
    @test graph.adjacency[1] == [1]
    @test graph.adjacency[2] == [2]
    @test isempty(graph.adjacency[3])
end

@testset "Outgoing edge retrieval" begin
    graph = GeometricGraph()

    A = point2(0, 0)
    B = point2(5, 0)
    C = point2(0, 5)

    node1 = GraphNode(1, A, :start)
    node2 = GraphNode(2, B, :goal)
    node3 = GraphNode(3, C, :goal)

    add_node!(graph, node1)
    add_node!(graph, node2)
    add_node!(graph, node3)

    add_edge!(
        graph,
        GraphEdge(node1, node2, LineSegment(A, B))
    )

    add_edge!(
        graph,
        GraphEdge(node1, node3, LineSegment(A, C))
    )

    outgoing = outgoing_edges(graph, 1)

    @test length(outgoing) == 2
    @test outgoing[1].to == 2
    @test outgoing[2].to == 3

    @test isempty(outgoing_edges(graph, 2))

    @test_throws ArgumentError outgoing_edges(graph, 0)
    @test_throws ArgumentError outgoing_edges(graph, 4)
end

@testset "Multiple geometric edges between nodes" begin
    graph = GeometricGraph()

    circle = Circle(point2(0, 0), 2.0)

    A = point2(2, 0)
    B = point2(0, 2)

    node1 = GraphNode(1, A, :tangent)
    node2 = GraphNode(2, B, :tangent)

    add_node!(graph, node1)
    add_node!(graph, node2)

    ccw_arc = circular_arc(
        circle, A, B;
        direction = :ccw
    )

    cw_arc = circular_arc(
        circle, A, B;
        direction = :cw
    )

    add_edge!(graph, GraphEdge(node1, node2, ccw_arc))
    add_edge!(graph, GraphEdge(node1, node2, cw_arc))

    outgoing = outgoing_edges(graph, 1)

    @test length(outgoing) == 2
    @test outgoing[1].weight ≈ pi
    @test outgoing[2].weight ≈ 3pi
    @test graph.adjacency[1] == [1, 2]
end

@testset "Graph edge endpoint consistency" begin
    graph = GeometricGraph()

    A = point2(0, 0)
    B = point2(5, 0)
    C = point2(10, 0)

    node1 = GraphNode(1, A, :start)
    node2 = GraphNode(2, B, :goal)

    add_node!(graph, node1)
    add_node!(graph, node2)

    wrong_source = GraphEdge(
        GraphNode(1, C, :start),
        GraphNode(2, B, :goal),
        LineSegment(C, B)
    )

    @test_throws ArgumentError add_edge!(graph, wrong_source)

    nonexistent_source = GraphEdge(
        GraphNode(3, C, :tangent),
        node2,
        LineSegment(C, B)
    )

    @test_throws ArgumentError add_edge!(graph, nonexistent_source)

    @test isempty(graph.edges)
end

@testset "Graph statistics" begin
    graph = GeometricGraph()

    A = point2(0, 0)
    B = point2(5, 0)

    node1 = GraphNode(1, A, :start)
    node2 = GraphNode(2, B, :goal)

    add_node!(graph, node1)
    add_node!(graph, node2)

    add_edge!(
        graph,
        GraphEdge(node1, node2, LineSegment(A, B))
    )

    stats = graph_statistics(graph)

    @test stats.node_count == 2
    @test stats.edge_count == 1
    @test stats.adjacency_count == 2
end
