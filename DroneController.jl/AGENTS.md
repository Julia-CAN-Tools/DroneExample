# DroneController Agent Instructions

Follow the repository `../AGENTS.md`. This package is the framework-neutral
planar drone control law.

- Do not add SRTModeling, SystemSimulator, CAN, TCP, or UI dependencies.
- Preserve finite, nonnegative, bounded thrust outputs.
- Invalid measurements and references must command zero thrust.
- Keep `control!` allocation-free after warmup.
- Runtime parameter validation, lifecycle state, and shutdown behavior belong in
  the experiment adapter.
- Verify with `julia --project=. test/runtests.jl`.
