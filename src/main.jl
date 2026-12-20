
using RobotOptimizer
using Plots: savefig

"""
    run_example(; show_plot=true, save_plot=true)

Run a complete RobotOptimizer demonstration.

Returns the environment, graph state, shortest-path result,
validation result, and plot.
"""
function run_example(;
    show_plot::Bool=true,
    save_plot::Bool=true
)
    println("\n========================================")
    println("       RobotOptimizer demonstration")
    println("========================================\n")

    # 1. Define physical obstacles
    obstacles = [
        Circle(point2(6, 0), 1.0),
        Circle(point2(11, 2.5), 1.0)
    ]

    # 2. Construct the environment
    environment = Environment(
        point2(0, 0),
        point2(18, 0),
        obstacles;
        robot_radius=0.5,
        safety_margin=0.5,
        speed=1.0
    )

    println("[1/5] Environment created")
    println("      Obstacles: ", length(obstacles))
    println("      Start: ", environment.start)
    println("      Goal: ", environment.goal)

    # 3. Build the navigation graph
    println("\n[2/5] Building navigation graph...")

    build_time = @elapsed begin
        graph_state = build_navigation_graph(environment)
    end

    graph = graph_state.graph
    statistics = graph_statistics(graph)

    println("      Graph construction time: ",
            round(build_time, digits=4), " seconds")
    println("      Graph statistics: ", statistics)
    println("      Nodes: ", length(graph.nodes))
    println("      Edges: ", length(graph.edges))

    # 4. Find the shortest path
    println("\n[3/5] Running shortest-path optimization...")

    optimization_time = @elapsed begin
        result = shortest_path(graph, 1, 2)
    end

    println("      Optimization time: ",
            round(optimization_time, digits=4), " seconds")

    if !result.found
        println("\nNo feasible path was found.")
        return (
            environment=environment,
            graph_state=graph_state,
            result=result,
            validation=nothing,
            plot=nothing
        )
    end

    println("      Path found!")
    println("      Distance: ",
            round(result.total_distance, digits=4))
    println("      Travel time: ",
            round(travel_time(result.path, environment.speed), digits=4))

    # 5. Validate the complete path
    println("\n[4/5] Validating the path...")

    validation = validate_path(result.path, environment)

    println("      Validation: ", validation)

    if !validation.valid
        error("The optimizer returned a path that failed validation.")
    end

    println("      Path is collision-free and valid.")

    # 6. Visualize and optionally save
    println("\n[5/5] Generating visualization...")

    navigation_plot = plot_navigation(
        environment,
        graph_state;
        result=result
    )

    if save_plot
        mkpath("results")
        output_file = joinpath("results", "navigation_demo.png")
        savefig(navigation_plot, output_file)
        println("      Plot saved to: ", output_file)
    end

    if show_plot
        display(navigation_plot)
    end

    println("\n========================================")
    println("       Execution completed")
    println("========================================\n")

    return (
        environment=environment,
        graph_state=graph_state,
        result=result,
        validation=validation,
        plot=navigation_plot
    )
end

# Execute automatically only when this file is run directly.
if abspath(PROGRAM_FILE) == abspath(@__FILE__)
    run_example()
end
