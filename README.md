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

## TCP monitor

Both DronePlantHIL and DroneControllerHIL publish the latest sample.
The control period remains 10 ms. Upgrade the simulator and dashboard together
on the existing ports. Both require SRT monitor protocol 2. External clients
must read the session schema and acknowledge results by checking the reply
to each parameter patch or command. Use the full-rate log for analysis
when telemetry samples are missing.

## Coordinated experiments

Both HIL runtime configurations default to `coordinated=true`. Their 100 Hz
loops keep publishing while idle. The plant holds its state and the controller
commands zero thrust. Use **Start** at port 8070 to apply staged settings,
reset both models and begin a new experiment. **Reset** applies the settings
and clears plot history without starting. The duration slider applies to both
runtimes. Physical model sliders tune the plant, while target altitude and
vertical gain tune the controller. The altitude panel uses each runtime's
elapsed time. Standalone adapter constructors retain automatic startup.
Explicitly selecting `coordinated=false` on a runtime also enables automatic
startup, including when the monitor is disabled.

**Stop** checks both controller thrust commands for zero before stopping the
plant. This confirms reported commands only. The first runtime to finish ends
the experiment. A stale state input trips the controller's 50 ms watchdog.
Loss of the owning control session faults an active coordinated runtime.
An unconfirmed stop is retried after reconnection. Check both runtimes before
restarting. TCP coordination does not synchronize individual control cycles.

Run the offline comparison and localhost V2 integration checks from DroneExample
with all three project environments instantiated (both adapters and bonitoapp).

```bash
julia --threads=4 --project=DronePlantHIL.jl scripts/test-coordination.jl
```

The MIL comparison uses lossless in-memory signals at a common 10 ms control
interval. The TCP tests use separate ephemeral ports. They do not open CAN
devices or establish physical safety.
