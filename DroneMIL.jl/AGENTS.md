# DroneMIL Agent Instructions

Follow the repository `../AGENTS.md`. This package is the small exploratory
closed-loop simulation for the planar drone.

- Import and run DronePlant and DroneController directly.
- Keep one constant-reference workflow; do not add scenario or evidence frameworks.
- Use CairoMakie directly for exploratory figures.
- Do not add CAN, TCP, SystemSimulator, or runtime entrypoints.
- Verify with `julia --project=. test/runtests.jl`.
