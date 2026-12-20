using Test

include("../src/RobotOptimizer.jl")
using .RobotOptimizer

include("test_geometry.jl")
include("test_common_tangents.jl")
include("test_arcs.jl")
include("test_collision.jl")
include("test_environment.jl")
include("test_path.jl")
include("test_path_validation.jl")
include("test_nodes.jl")
include("test_edges.jl")
include("test_graph.jl")
include("test_graph_builder.jl")
include("test_tangent_candidates.jl")
include("test_tangent_validation.jl")
include("test_tangent_graph_builder.jl")
include("test_obstacle_arc_builder.jl")
include("test_navigation_graph_builder.jl")
include("test_dijkstra.jl")

