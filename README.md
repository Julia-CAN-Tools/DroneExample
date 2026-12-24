# DroneExample

## Phase 4 experiments

Run from this repository with the matching SRTCore checkout next door.
Build the Linux shared-memory helper for every mode. Run the
trajectory comparisons and a two-second simulation with these commands.

```bash
julia ../SRTCore/SystemSimulator.jl/deps/build.jl
julia --threads=4 --project=DroneExperiment.jl DroneExperiment.jl/test/runtests.jl
julia --threads=4 --project=DroneExperiment.jl -e 'using DroneExperiment; r = DroneExperiment.simulate(mode=:sil,duration=2.0); println(size(r.samples))'
```

Finite runs need at least three default Julia threads. A column records the
controller input and resulting output. Independent release times can change
trajectories. Inspect `releases` for skipped or invalid controller ticks and
`dropped` for staging losses. The returned time vector indexes columns of the sample matrix. Its rows
are y, z, theta, vy, vz, omega, T1 and T2. Choose mode=:mil for the local
bus, mode=:sil for separate processes, or mode=:offline_can with dt=0.01
for frame conversion without opening devices. The default is local MIL.

Pass logfile="trial.csv" to retain the complete trace under logs/ and
write its sequence index after the run. Choose a new basename each time.
An optional monitor_port starts a localhost V2 telemetry stream with a
whole-millisecond period. The example stream is read-only.

## Independent deployment

The session process creates the control channels and relays telemetry to
shared history. A model and gateway exchange the latest values through
dedicated triple buffers. The session prints channel paths, group numbers
and the registry ID for C++ drivers. Each group has two reader lanes and
1024 staging slots. C reader index 1 is available to an additional driver.
See the sibling `SRTCore/SystemSimulator.jl/deps/srt_ipc.h` contract.
Logger and monitor processes attach only to the history mapping.
The model, CAN gateway, logger
and monitor attach independently. Only the model process calls its integrator
or control law. The gateway publishes the incoming group and reads the
outgoing group. Neither process waits for the other's step number. The model entrypoint loads the model adapters and runtime; the gateway entrypoint loads the CAN catalogs and gateway without importing the numerical models.

| Host role | Model writes | Gateway writes |
| --- | --- | --- |
| plant | `plant_state` | `controller_command_rx` |
| controller | `controller_command` | `plant_state_rx` |

Run the commands from this example repository. Use Julia 1.13 with the local
project instantiated and build the native helper on each host. The session
process prints the shared-memory path and UInt64 session identifier. Substitute
those values for `PATH` and `SESSION` in subsequent commands on the **same host**.

In one terminal on the plant host:

```bash
julia --project=DroneExperiment.jl DroneExperiment.jl/examples/deploy.jl session plant
```

In another terminal on that host, start its gateway:

```bash
julia --project=DroneExperiment.jl DroneExperiment.jl/examples/deploy.jl gateway plant PATH SESSION vcan2 vcan0
```

For an isolated same-host virtual test, create another session for the controller
role, then start its two services using the controller session's own values:

```bash
julia --project=DroneExperiment.jl DroneExperiment.jl/examples/deploy.jl session controller
julia --project=DroneExperiment.jl DroneExperiment.jl/examples/deploy.jl gateway controller PATH SESSION vcan0 vcan2
julia --project=DroneExperiment.jl DroneExperiment.jl/examples/deploy.jl model controller PATH SESSION
```

After the controller model is running, start the plant model using the plant
session values. Starting the controller first avoids letting the simulated
plant evolve for a long time before its peer is ready.

```bash
julia --project=DroneExperiment.jl DroneExperiment.jl/examples/deploy.jl model plant PATH SESSION
```

The first interface is TX and the optional second is RX. The gateway verifies
that virtual interfaces are UP kernel vcan devices before opening them. The
model and TX periods are 10 ms; RX polls at 1 ms. Inspect both virtual interfaces
before running. The former finite `simulate(mode=:vcan)` entrypoint has been
replaced by these independently scheduled processes. `simulate(mode=:offline_can)`
uses the in-memory codec on independently scheduled models.

For two physical Linux hosts, use the same role-specific session and model
commands on each host. The controller host can be a 64-bit little-endian
Linux Raspberry Pi. On an isolated, configured physical CAN bus, the gateway
command takes one interface (both directions) and the explicit physical flag:

```bash
julia --project=DroneExperiment.jl DroneExperiment.jl/examples/deploy.jl gateway plant PATH SESSION can0 --physical
julia --project=DroneExperiment.jl DroneExperiment.jl/examples/deploy.jl gateway controller PATH SESSION can0 --physical
```

Run only the matching role command on each host. Both interfaces must have
matching bit rates and compatible transceivers, wiring and termination.
The physical flag explicitly permits opening the configured CAN device.
Obtain explicit approval immediately before any physical transmission;
offline tests do not authorize hardware use. The live protocol does not carry
sender timestamps or sequence counters, and local receive freshness cannot
prove sender freshness under transport backlog. Validate loaded timing and
watchdogs independently before physical use.

A logger or monitor can attach to either group on either host without the model
or gateway invoking it. For example, on the plant host:

```bash
julia --project=DroneExperiment.jl DroneExperiment.jl/examples/deploy.jl logger plant PATH SESSION plant_state trial.csv
julia --project=DroneExperiment.jl DroneExperiment.jl/examples/deploy.jl monitor plant PATH SESSION plant_state 9101
```

The monitor serves read-only V2 telemetry on loopback. The logger records every
available sequence and reports invalid or overwritten records. Choose a new CSV
basename. Session capacity is 1024 records per group.

Stop the controller model first, then the controller gateway so its shutdown
can attempt zero command. Stop the plant processes and observers, followed by
the session owners. Ctrl+C shuts down each process independently. A failed
CAN link can prevent a zero frame from arriving, so the receiver must enforce
its own timeout. The simulated plant uses zero actuation if commands are
missing or stale. The controller publishes invalid zero if state is unavailable.
Restart using a fresh session after a process failure; writer ownership remains
claimed for the lifetime of the session.
