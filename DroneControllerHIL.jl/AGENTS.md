# DroneControllerHIL Agent Instructions

Follow the repository `../AGENTS.md`. This package adapts DroneController to
SystemSimulator and SocketCAN.

- Do not duplicate the controller law or add a DroneMIL/SRTModeling dependency.
- At 100 Hz receive state on `vcan2` and publish thrust on `vcan0`.
- Inactive, stale, invalid, fault, and shutdown paths must command zero thrust.
- Preserve CAN IDs/scales, ports 9300/9301, and the 50 ms watchdog.
- Runtime entrypoints transmit and are not offline checks.
- Verify offline with `julia --project=. test/runtests.jl`.
