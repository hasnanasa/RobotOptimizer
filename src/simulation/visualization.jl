
"""
    plot_navigation(environment, graph_state; result=nothing, show_graph=true)

Visualize the robot navigation environment, inflated obstacles,
candidate graph, and optionally the shortest path.

Returns a Plots.Plot object.
"""

function plot_navigation(
    environment::Environment,
    graph_state::GraphBuildState;
    result::Union{Nothing,ShortestPathResult}=nothing,
    show_graph::Bool=true,
    show_original::Bool=true
)
    graph = graph_state.graph

    plt = plot(
        xlabel="X",
        ylabel="Y",
        title="Robot Navigation — Geometric Path Planning",
        aspect_ratio=:equal,
        legend=:outerright,
        grid=true,
        size=(1000, 750)
    )

    # --------------------------------------------------
    # 1. Inflated forbidden regions
    # --------------------------------------------------

    theta = range(0, 2π; length=200)

    for (i, circle) in enumerate(environment.forbidden_regions)
        x = real(circle.center) .+ circle.radius .* cos.(theta)
        y = imag(circle.center) .+ circle.radius .* sin.(theta)

        plot!(
            plt,
            Plots.Shape(collect(x), collect(y));
            fillcolor=:orange,
            fillalpha=0.18,
            linecolor=:orange,
            linewidth=2,
            label=i == 1 ? "Inflated obstacles" : ""
        )
    end

    # --------------------------------------------------
    # 2. Original physical obstacles
    # --------------------------------------------------

    if show_original
        for (i, circle) in enumerate(environment.obstacles)
            x = real(circle.center) .+ circle.radius .* cos.(theta)
            y = imag(circle.center) .+ circle.radius .* sin.(theta)

            plot!(
                plt,
                Plots.Shape(collect(x), collect(y));
                fillcolor=:gray,
                fillalpha=0.55,
                linecolor=:black,
                linewidth=1.5,
                label=i == 1 ? "Physical obstacles" : ""
            )
        end
    end

    # --------------------------------------------------
    # 3. Candidate graph
    # --------------------------------------------------

    if show_graph
        first_edge = true

        for edge in graph.edges
            primitive = edge.primitive

            if primitive isa LineSegment
                x = [
                    real(primitive.start),
                    real(primitive.finish)
                ]

                y = [
                    imag(primitive.start),
                    imag(primitive.finish)
                ]

            elseif primitive isa CircularArc
                t = range(0, 1; length=60)
                points = [point_on_arc(primitive, u) for u in t]

                x = real.(points)
                y = imag.(points)
            else
                continue
            end

            plot!(
                plt,
                x,
                y;
                color=:steelblue,
                linewidth=1.2,
                alpha=0.55,
                label=first_edge ? "Candidate graph" : ""
            )

            first_edge = false
        end
    end

    # --------------------------------------------------
    # 4. Tangent nodes
    # --------------------------------------------------

    tangent_nodes = filter(
        node -> node.kind == :tangent,
        graph.nodes
    )

    if !isempty(tangent_nodes)
        scatter!(
            plt,
            [real(node.point) for node in tangent_nodes],
            [imag(node.point) for node in tangent_nodes];
            color=:black,
            markersize=3,
            label="Tangent points"
        )
    end

    # --------------------------------------------------
    # 5. Shortest path
    # --------------------------------------------------

    if result !== nothing && result.found && result.path !== nothing

        for primitive in result.path.primitives

            if primitive isa LineSegment
                x = [
                    real(primitive.start),
                    real(primitive.finish)
                ]

                y = [
                    imag(primitive.start),
                    imag(primitive.finish)
                ]

            elseif primitive isa CircularArc
                t = range(0, 1; length=100)
                points = [point_on_arc(primitive, u) for u in t]

                x = real.(points)
                y = imag.(points)
            end

            plot!(
                plt,
                x,
                y;
                color=:blue,
                linewidth=4,
                label=""
            )
        end

        # Add one legend entry for the complete route.
        plot!(
            plt,
            [NaN],
            [NaN];
            color=:blue,
            linewidth=4,
            label="Shortest path"
        )
    end

    # --------------------------------------------------
    # 6. Start and goal
    # --------------------------------------------------

    scatter!(
        plt,
        [real(environment.start)],
        [imag(environment.start)];
        color=:green,
        markersize=9,
        marker=:circle,
        label="Start"
    )

    scatter!(
        plt,
        [real(environment.goal)],
        [imag(environment.goal)];
        color=:red,
        markersize=9,
        marker=:star5,
        label="Goal"
    )

    # --------------------------------------------------
    # 7. Display route information
    # --------------------------------------------------

    if result !== nothing
        if result.found
            title!(
                plt,
                "Shortest path — Distance: $(round(result.total_distance, digits=3))"
            )
        else
            title!(plt, "No feasible path found")
        end
    end

    return plt
end
