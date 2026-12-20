
module RobotOptimizer
using DataStructures: PriorityQueue, enqueue!, dequeue_pair!
using Plots
export Point2, point2
export Circle, inflate_obstacle
export point_distance, closest_point_on_segment
export distance_point_segment
export tangent_points, tangent_error
export TangentSegment, common_tangents
export CircularArc, circular_arc
export arc_length, point_on_arc
export segment_clear_of_circle
export point_on_directed_arc, distance_point_arc
export arc_clear_of_circle
export Environment
export LineSegment, segment_length
export Path, PathPrimitive
export segment_start, segment_end
export path_length, travel_time, path_is_continuous
export PathValidationResult, validate_path
export GraphNode
export GraphEdge
export GeometricGraph
export add_node!, add_edge!
export outgoing_edges, graph_statistics
export validate_obstacle_separation
export GraphBuildState
export add_or_get_node!, register_obstacle!
export TangentCandidate
export generate_tangent_candidates
export tangent_candidate_clear
export add_valid_tangent_edges!
export add_obstacle_arc_edges!
export build_navigation_graph
export ShortestPathResult, shortest_path
export plot_navigation




include("geometry/points.jl")
include("geometry/circles.jl")
include("environment/environment.jl")
include("geometry/distances.jl")
include("geometry/tangents.jl")
include("geometry/common_tangents.jl")

include("geometry/arcs.jl")
include("geometry/line_segments.jl")
include("graph/path.jl")
include("safety/collision_detection.jl")
include("safety/path_validation.jl")
include("graph/nodes.jl")
include("graph/edges.jl")
include("graph/graph.jl")
include("graph/graph_builder.jl")
include("graph/tangent_candidates.jl")
include("safety/tangent_validation.jl")
include("graph/tangent_graph_builder.jl")
include("graph/obstacle_arc_builder.jl")
include("graph/navigation_graph_builder.jl")
include("optimization/dijkstra.jl")
include("simulation/visualization.jl")
end
