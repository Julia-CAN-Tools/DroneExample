import CairoMakie as Makie

"""
    plot_results(result; filename=nothing)

Plot position, pitch angle, and rotor thrust with Makie. If `filename` is
provided, the figure is also saved to that path.
"""
function plot_results(
    result::SimulationResult;
    filename::Union{Nothing,AbstractString}=nothing,
)
    figure = Makie.Figure(size=(900, 700))

    position = Makie.Axis(
        figure[1, 1];
        ylabel="position (m)",
    )
    Makie.lines!(position, result.time, result.y; label="y")
    Makie.lines!(position, result.time, result.z; label="z")
    Makie.hlines!(
        position,
        [result.reference_y, result.reference_z];
        label="references",
        linestyle=:dash,
    )
    Makie.axislegend(position; position=:rt)

    attitude = Makie.Axis(
        figure[2, 1];
        ylabel="angle (rad)",
    )
    Makie.lines!(attitude, result.time, result.theta; label="theta")
    Makie.axislegend(attitude; position=:rt)

    thrust = Makie.Axis(
        figure[3, 1];
        xlabel="time (s)",
        ylabel="thrust (N)",
    )
    Makie.lines!(thrust, result.time, result.T1; label="T1")
    Makie.lines!(thrust, result.time, result.T2; label="T2")
    Makie.axislegend(thrust; position=:rt)

    Makie.linkxaxes!(position, attitude, thrust)
    Makie.hidexdecorations!(position; grid=false)
    Makie.hidexdecorations!(attitude; grid=false)

    filename === nothing || Makie.save(filename, figure)
    return figure
end
