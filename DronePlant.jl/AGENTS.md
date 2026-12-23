# DronePlant Agent Instructions

Follow the repository `../AGENTS.md`. This package is the framework-neutral
planar drone plant.

- Do not add SRTModeling, SystemSimulator, CAN, TCP, or UI dependencies.
- Preserve state order `[y, z, theta, vy, vz, omega]`, SI units, and dynamics signs.
- Use the standard SciML `ODEProblem`/integrator interface with fixed-step RK4.
- Keep the warmed integrator `step!` path allocation-free.
- Runtime input/parameter validation and state clamps belong in the experiment adapter.
- Verify with `julia --project=. test/runtests.jl`.
