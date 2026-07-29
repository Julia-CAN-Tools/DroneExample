using DroneController
using DroneMIL
using DronePlant

reference = DroneReference(y=1.0, z=5.0)
result = simulate(reference=reference)
plot_path = joinpath(@__DIR__, "drone_results.svg")
plot_results(
    result;
    filename=plot_path,
)

println("Final position: y=$(result.y[end]) m, z=$(result.z[end]) m")
println("Plot written to: $plot_path")
