# DroneMIL

A small closed-loop simulation for exploring the planar drone.

```julia
using DroneController
using DroneMIL
using DronePlant

reference = DroneReference(y=1.0, z=5.0)
result = simulate(reference=reference)
plot_results(result; filename="drone_results.svg")
```

The result has directly accessible vectors such as `result.time`, `result.y`,
`result.z`, `result.theta`, `result.T1`, and `result.T2`.
The plant trajectory is advanced with DronePlant's fixed-step RK4
DifferentialEquations integrator, and figures are produced with CairoMakie.

Run the complete example with:

```bash
julia --project=. examples/run_simulation.jl
```
