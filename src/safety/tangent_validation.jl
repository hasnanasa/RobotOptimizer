"""
    tangent_candidate_clear(candidate, environment; tolerance=1e-9)

Check whether a tangent candidate is collision-free against
all inflated obstacles not associated with its endpoints.

Boundary contact is permitted.
"""
function tangent_candidate_clear(
    candidate::TangentCandidate,
    environment::Environment;
    tolerance::Real = 1e-9
)
    isfinite(tolerance) && tolerance >= 0 ||
        throw(ArgumentError(
            "Tolerance must be finite and nonnegative."
        ))

    obstacles = environment.forbidden_regions

    # Identify obstacles associated with the tangent endpoints.
    ignored_obstacles = Int[]

    for index in (candidate.obstacle1, candidate.obstacle2)
        index === nothing && continue

        1 <= index <= length(obstacles) ||
            throw(ArgumentError(
                "Candidate contains an invalid obstacle index."
            ))

        push!(ignored_obstacles, index)
    end

    # Check the segment against every other obstacle.
    for (index, obstacle) in enumerate(obstacles)

        index in ignored_obstacles && continue

        if !segment_clear_of_circle(
            candidate.point1,
            candidate.point2,
            obstacle;
            tolerance=tolerance
        )
            return false
        end
    end

    return true
end
