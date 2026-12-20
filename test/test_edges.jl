@testset "Straight geometric graph edges" begin
    A = point2(0, 0)
    B = point2(3, 4)

    node_a = GraphNode(1, A, :start)
    node_b = GraphNode(2, B, :goal)

    line = LineSegment(A, B)

    edge = GraphEdge(node_a, node_b, line)

    @test edge.from == 1
    @test edge.to == 2
    @test edge.primitive === line
    @test edge.weight ≈ 5.0
    @test edge.weight ≈ segment_length(edge.primitive)
end

@testset "Circular arc graph edges" begin
    circle = Circle(point2(0, 0), 2.0)

    A = point2(2, 0)
    B = point2(0, 2)

    arc = circular_arc(circle, A, B; direction = :ccw)

    node_a = GraphNode(1, A, :tangent)
    node_b = GraphNode(2, B, :tangent)

    edge = GraphEdge(node_a, node_b, arc)

    @test edge.from == 1
    @test edge.to == 2
    @test edge.primitive === arc
    @test edge.weight ≈ pi
    @test edge.weight ≈ arc_length(arc)
end

@testset "Edge endpoint validation" begin
    node_a = GraphNode(1, point2(0, 0), :start)
    node_b = GraphNode(2, point2(5, 0), :goal)

    wrong_start = LineSegment(point2(1, 0), point2(5, 0))
    wrong_finish = LineSegment(point2(0, 0), point2(4, 0))

    @test_throws ArgumentError GraphEdge(
        node_a, node_b, wrong_start
    )

    @test_throws ArgumentError GraphEdge(
        node_a, node_b, wrong_finish
    )
end

@testset "Edge tolerance and weight validation" begin
    node_a = GraphNode(1, point2(0, 0), :start)
    node_b = GraphNode(2, point2(5, 0), :goal)

    almost_line = LineSegment(point2(0, 0), point2(5 + 1e-9, 0))

    @test_nowarn GraphEdge(
        node_a, node_b, almost_line;
        tolerance = 1e-8
    )

    @test_throws ArgumentError GraphEdge(
        node_a, node_b, almost_line;
        tolerance = -1.0
    )

    @test_throws ArgumentError GraphEdge(
        node_a, node_b, almost_line;
        tolerance = Inf
    )
end

@testset "Directed edge identity" begin
    A = point2(0, 0)
    B = point2(5, 0)

    node_a = GraphNode(1, A, :start)
    node_b = GraphNode(2, B, :goal)

    forward = GraphEdge(node_a, node_b, LineSegment(A, B))
    backward = GraphEdge(node_b, node_a, LineSegment(B, A))

    @test forward.from == 1
    @test forward.to == 2

    @test backward.from == 2
    @test backward.to == 1

    @test forward.weight ≈ backward.weight
end

