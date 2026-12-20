@testset "Geometric graph nodes" begin
    start = GraphNode(1, point2(0, 0), :start)
    goal = GraphNode(2, point2(10, 10), :goal)
    tangent = GraphNode(3, point2(5, 5), :tangent)

    @test start.id == 1
    @test start.point == point2(0, 0)
    @test start.kind == :start

    @test goal.kind == :goal
    @test tangent.kind == :tangent

    @test_throws ArgumentError GraphNode(0, point2(0, 0), :start)
    @test_throws ArgumentError GraphNode(-1, point2(0, 0), :goal)
    @test_throws ArgumentError GraphNode(4, point2(0, 0), :unknown)
    @test_throws ArgumentError GraphNode(5, point2(Inf, 0), :tangent)
end

@testset "Node identity" begin
    node1 = GraphNode(1, point2(2, 3), :tangent)
    node2 = GraphNode(2, point2(2, 3), :tangent)

    @test node1.id != node2.id
    @test node1.point == node2.point
end
