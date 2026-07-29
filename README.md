# DroneExample

Planar drone example organized into core, MIL, and HIL layers.

| Layer | Plant | Controller |
| --- | --- | --- |
| Core | `DronePlant.jl` | `DroneController.jl` |
| MIL | `DroneMIL.jl` | `DroneMIL.jl` |
| HIL | `DronePlantHIL.jl` | `DroneControllerHIL.jl` |

Run offline checks:

```bash
julia --project=DronePlant.jl DronePlant.jl/test/runtests.jl
julia --project=DroneController.jl DroneController.jl/test/runtests.jl
julia --project=DroneMIL.jl DroneMIL.jl/test/runtests.jl
julia --project=DronePlantHIL.jl DronePlantHIL.jl/test/runtests.jl
julia --project=DroneControllerHIL.jl DroneControllerHIL.jl/test/runtests.jl
```

Check virtual-HIL prerequisites without launching:

```bash
./scripts/run-drone-hil.sh --check
```

With verified `vcan0` and `vcan2`, start the virtual loop:

```bash
./scripts/run-drone-hil.sh
```

Dashboard: <http://127.0.0.1:8070>

Runtime logs are written to `logs/`.

See [AGENTS.md](AGENTS.md) for package boundaries and safety requirements.
