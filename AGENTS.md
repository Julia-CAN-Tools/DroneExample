# DroneExample Agent Instructions

These instructions apply to the entire `DroneExample` repository. Read a
package's own `AGENTS.md` before editing that package.

## Repository contents

| Package | Responsibility | Normal verification |
| --- | --- | --- |
| `DronePlant.jl` | Framework-independent planar plant | Offline unit tests |
| `DroneController.jl` | Framework-independent control law | Offline unit tests |
| `DroneMIL.jl` | Direct plant/controller simulation | Offline unit tests |
| `DronePlantHIL.jl` | SystemSimulator/CAN plant adapter | Offline tests; verified-vcan integration |
| `DroneControllerHIL.jl` | SystemSimulator/CAN controller adapter | Offline tests; verified-vcan integration |

The dependency direction is:

```text
DronePlant + DroneController <- DroneMIL
SRTCore/SystemSimulator + DronePlant <- DronePlantHIL
SRTCore/SystemSimulator + DroneController <- DroneControllerHIL
SRTCore/UI/SRTBonito connects to HIL monitor sockets
```

Core packages must not depend on CAN, SystemSimulator, TCP, Bonito, or lifecycle
code. HIL adapters own transport, monitoring, validation, watchdogs, and safe
shutdown behavior.

## Change discipline

1. Inspect repository status, the nearest `AGENTS.md`, and relevant entrypoints.
2. Preserve unrelated and pre-existing changes.
3. Keep relative `[sources]` paths to sibling `../SRTCore` packages.
4. Update all affected consumers when changing signals, parameters, or APIs.
5. Do not edit generated logs, evidence, coverage, caches, or build output.
6. Do not commit, push, configure remotes, or rewrite history unless requested.

All runtime and test logger files must be created under repository-level
`logs/`. Do not restore package-local log paths.

## Standard verification

```bash
julia --project=DronePlant.jl DronePlant.jl/test/runtests.jl
julia --project=DroneController.jl DroneController.jl/test/runtests.jl
julia --project=DroneMIL.jl DroneMIL.jl/test/runtests.jl
julia --project=DronePlantHIL.jl DronePlantHIL.jl/test/runtests.jl
julia --project=DroneControllerHIL.jl DroneControllerHIL.jl/test/runtests.jl
```

These package tests are offline. Use the launcher's `--check` mode for read-only
virtual-HIL prerequisite validation.

## Integration contract

| Process | Receive | Transmit | Cadence | Monitor |
| --- | --- | --- | --- | --- |
| `DronePlantHIL` | `vcan0` thrust | `vcan2` state | 100 Hz | 9100/9101 |
| `DroneControllerHIL` | `vcan2` state | `vcan0` thrust | 100 Hz | 9300/9301 |

The dashboard uses port 8070. Do not silently change CAN IDs/scaling, cadence,
ports, safety limits, lifecycle defaults, or monitor protocol order.

Start only the read-only prerequisite check with:

```bash
./scripts/run-drone-hil.sh --check
```

Start the verified virtual loop with:

```bash
./scripts/run-drone-hil.sh
```

## Control safety

- Thrust must be finite and bounded before encoding.
- Inactive, stale-input, invalid-input, fault, and shutdown paths must command
  zero thrust.
- Preserve the state watchdog and final zero-thrust frame.
- Keep controller shutdown ahead of plant shutdown.
- SystemSimulator hot paths must remain allocation-free.

## Physical HIL boundary

Explicit approval is required immediately before physical CAN transmission,
actuator/controller startup, log replay, `sudo`, kernel module changes, interface
reconfiguration, or any operation that could energize hardware. Approval for a
virtual run does not authorize a physical run.

## Completion report

Report changed packages, checks and outcomes, skipped CAN/hardware checks, and
remaining safety or compatibility risks.
