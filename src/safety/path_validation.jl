"""
Result of validating a robot path.

`primitive_index` and `obstacle_index` are `nothing`
when they are not relevant.
"""
struct PathValidationResult
    valid::Bool
    reason::Symbol
    primitive_index::Union{Nothing, Int}
    obstacle_index::Union{Nothing, Int}
end

"""
    validate_path(path, environment; tolerance=1e-8)

Validate a path against an environment.

Checks:
1. The path begins at the environment start.
2. The path ends at the environment goal.
3. Consecutive primitives are connected.
4. No primitive enters an inflated obstacle.

Boundary contact is allowed within the collision tolerance.
"""
function validate_path(
    path::Path,
    environment::Environment;
    tolerance::Real = 1e-8
)
    if !isfinite(tolerance) || tolerance < 0
        throw(ArgumentError("Tolerance must be finite and nonnegative."))
    end

    primitives = path.primitives

    # An empty path is valid only when start and goal coincide.
    if isempty(primitives)
        if abs(environment.goal - environment.start) <= tolerance
            return PathValidationResult(true, :valid, nothing, nothing)
        else
            return PathValidationResult(false, :empty_path, nothing, nothing)
        end
    end

    # Check the path's initial position.
    if abs(segment_start(primitives[1]) - environment.start) > tolerance
        return PathValidationResult(false, :incorrect_start, 1, nothing)
    end

    # Check the path's final position.
    last_index = length(primitives)

    if abs(segment_end(primitives[last_index]) - environment.goal) > tolerance
        return PathValidationResult(
            false, :incorrect_goal, last_index, nothing
        )
    end

    # Check continuity between consecutive primitives.
    for i in 1:(last_index - 1)
        if abs(segment_end(primitives[i]) -
               segment_start(primitives[i + 1])) > tolerance

            return PathValidationResult(
                false, :disconnected_primitives, i, nothing
            )
        end
    end

    # Check every primitive against every inflated obstacle.
    for (i, primitive) in enumerate(primitives)
        for (j, obstacle) in enumerate(environment.forbidden_regions)

            clear = if primitive isa LineSegment
                segment_clear_of_circle(
                    primitive.start,
                    primitive.finish,
                    obstacle;
                    tolerance = tolerance
                )
            else
                arc_clear_of_circle(
                    primitive,
                    obstacle;
                    tolerance = tolerance
                )
            end

            if !clear
                return PathValidationResult(
                    false, :collision, i, j
                )
            end
        end
    end

    return PathValidationResult(true, :valid, nothing, nothing)
end
