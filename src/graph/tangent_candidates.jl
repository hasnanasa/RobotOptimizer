"""
A geometric tangent candidate connecting two points.

`kind` identifies the tangent source:
- :start
- :goal
- :external
- :internal

`obstacle1` and `obstacle2` identify the obstacles
associated with the endpoints. `nothing` represents
a terminal point (start or goal).
"""
struct TangentCandidate
    kind::Symbol
    point1::Point2
    point2::Point2
    obstacle1::Union{Nothing,Int}
    obstacle2::Union{Nothing,Int}

    function TangentCandidate(
        kind::Symbol,
        point1::Point2,
        point2::Point2,
        obstacle1::Union{Nothing,Integer},
        obstacle2::Union{Nothing,Integer}
    )
        kind in (:start, :goal, :external, :internal) ||
            throw(ArgumentError("Invalid tangent candidate kind."))

        all(isfinite, (real(point1), imag(point1),
                       real(point2), imag(point2))) ||
            throw(ArgumentError("Candidate points must be finite."))

        for index in (obstacle1, obstacle2)
            index === nothing && continue

            index > 0 ||
                throw(ArgumentError("Obstacle indices must be positive."))
        end

        if kind in (:start, :goal)
            obstacle1 === nothing && obstacle2 !== nothing ||
                throw(ArgumentError(
                    "Terminal candidates must connect a terminal to an obstacle."
                ))
        else
            obstacle1 !== nothing && obstacle2 !== nothing ||
                throw(ArgumentError(
                    "Common tangent candidates require two obstacle indices."
                ))

            obstacle1 != obstacle2 ||
                throw(ArgumentError(
                    "A common tangent must connect two different obstacles."
                ))
        end

        new(
            kind,
            point1,
            point2,
            obstacle1 === nothing ? nothing : Int(obstacle1),
            obstacle2 === nothing ? nothing : Int(obstacle2)
        )
    end
end
"""
    generate_tangent_candidates(environment; tolerance=1e-8)

Generate all geometric tangent candidates between:

- The start and every inflated obstacle.
- The goal and every inflated obstacle.
- Every pair of inflated obstacles.

Candidates are generated geometrically. Collision filtering
against other obstacles is deliberately performed later.
"""
function generate_tangent_candidates(
    environment::Environment;
    tolerance::Real = 1e-8
)
    isfinite(tolerance) && tolerance >= 0 ||
        throw(ArgumentError(
            "Tolerance must be finite and nonnegative."
        ))

    candidates = TangentCandidate[]

    obstacles = environment.forbidden_regions

    # --------------------------------------------------
    # 1. Start-to-obstacle and goal-to-obstacle tangents
    # --------------------------------------------------

    terminals = (
        (:start, environment.start),
        (:goal, environment.goal)
    )

    for (kind, terminal) in terminals

        for (obstacle_index, obstacle) in enumerate(obstacles)

            T1, T2 = tangent_points(terminal, obstacle)

            # Avoid duplicate solutions when the terminal
            # lies on the obstacle boundary.
            contact_points = Point2[T1]

            if abs(T2 - T1) > tolerance
                push!(contact_points, T2)
            end

            for contact in contact_points

                push!(
                    candidates,
                    TangentCandidate(
                        kind,
                        terminal,
                        contact,
                        nothing,
                        obstacle_index
                    )
                )
            end
        end
    end

    # --------------------------------------------------
    # 2. Common tangents between obstacle pairs
    # --------------------------------------------------

    for i in 1:length(obstacles)-1

        for j in i+1:length(obstacles)

            tangents = common_tangents(
                obstacles[i],
                obstacles[j]
            )

            for tangent in tangents

                push!(
                    candidates,
                    TangentCandidate(
                        tangent.kind,
                        tangent.point1,
                        tangent.point2,
                        i,
                        j
                    )
                )
            end
        end
    end

    return candidates
end
