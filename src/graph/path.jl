"""
A path consisting of an ordered sequence of straight segments
and circular arcs.
"""
const PathPrimitive = Union{LineSegment, CircularArc}

struct Path
    primitives::Vector{PathPrimitive}
end

Path() = Path(PathPrimitive[])

function Path(primitives::AbstractVector{<:Union{LineSegment, CircularArc}})
    return Path(PathPrimitive[primitives...])
end

# Start and end points of each primitive.

segment_start(segment::LineSegment) = segment.start
segment_end(segment::LineSegment) = segment.finish

segment_start(arc::CircularArc) = point_on_arc(arc, 0.0)
segment_end(arc::CircularArc) = point_on_arc(arc, 1.0)

# Length of each primitive.

segment_length(arc::CircularArc) = arc_length(arc)

"""
    path_length(path)

Calculate the total geometric length of a path.
"""
path_length(path::Path) =
    sum(segment_length(primitive) for primitive in path.primitives; init=0.0)

"""
    travel_time(path, speed)

Calculate travel time for a path at constant positive speed.
"""
function travel_time(path::Path, speed::Real)
    isfinite(speed) && speed > 0 ||
        throw(ArgumentError("Speed must be positive and finite."))

    return path_length(path) / speed
end

"""
    path_is_continuous(path; tolerance=1e-8)

Check whether consecutive primitives connect within tolerance.
"""
function path_is_continuous(path::Path; tolerance::Real=1e-8)
    isfinite(tolerance) && tolerance >= 0 ||
        throw(ArgumentError("Tolerance must be finite and nonnegative."))

    for i in 1:(length(path.primitives) - 1)
        current_end = segment_end(path.primitives[i])
        next_start = segment_start(path.primitives[i + 1])

        if abs(current_end - next_start) > tolerance
            return false
        end
    end

    return true
end
