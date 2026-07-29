# DronePlantHIL Agent Instructions

Follow the repository `../AGENTS.md`. This package adapts DronePlant to
SystemSimulator and SocketCAN.

- Do not duplicate the plant dynamics or add a DroneMIL/SRTModeling dependency.
- At 100 Hz receive thrust on `vcan0` and publish state on `vcan2`.
- Preserve CAN IDs/scales, ports 9100/9101, lifecycle behavior, and state clamps.
- The plant dashboard and its environment live in `bonitoapp/`.
- Runtime entrypoints open sockets and are not offline checks.
- Launching `bonitoapp/app.jl` is an integration action, not an offline check.
- Verify offline with `julia --project=. test/runtests.jl`.
