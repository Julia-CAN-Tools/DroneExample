# Pace the deterministic MIL experiment for live, read-only observation.
# No CAN device is opened. The monitor owns its own snapshot reader.
using DroneExperiment, SystemSimulator
import DroneController as DC
import DronePlant as DP
import SRTMonitor

function run_live_mil(; duration=120.0, port=9101)
    dt = 0.01
    plant = DP.DroneParameters()
    reference = DC.DroneReference(y=1.0, z=5.0)
    controller = DC.DroneControllerParams(m=plant.m, g=plant.g, d=plant.d)
    settings = (; duration, dt, reference, initial_state=DP.DroneState(), plant, controller)
    clock = collect(0.0:dt:duration)
    groups = DroneExperiment.REGISTRY.groups
    x = only(g for g in groups if g.name == :plant_state)
    u = only(g for g in groups if g.name == :controller_command)
    names = ["elapsed", x.names..., u.names..., "z_ref", "running", "duration"]
    units = ["s", x.units..., u.units..., "m", "1", "s"]
    trace = LocalSignalBus(SignalRegistry([SignalGroup(:trace, :demo, names, units)]))
    writer = bind_writer(trace, :trace, :demo)
    reader = bind_reader(trace, :trace)
    sample = SignalBuffer(writer)
    monitor = SRTMonitor.serve(reader; out_port=port, period_ms=10, batch_size=1,
                               metadata=Dict(n => (unit=v,) for (n,v) in zip(names,units)))
    stop = Ref(false)
    monitor_task = @async SRTMonitor.run_monitor!(monitor, reader; stop=()->stop[])
    try
        println("Waiting for the dashboard telemetry connection on port $port")
        flush(stdout)
        while monitor.session[] == 0
            sleep(0.05)
        end
        println("Starting device-free drone MIL simulation ($duration s).")
        epoch = Ref{UInt64}(0)
        function observe(k,t,state,command)
            # Pacing belongs to this demonstration coordinator, outside the model tick.
            k == 0 && (epoch[] = monotonic_ns())
            due = epoch[] + round(UInt64,t*1e9)
            now = monotonic_ns()
            now < due && sleep((due-now)/1e9)
            sample[1] = t
            copyto!(sample.values,2,state.values,1,length(state))
            copyto!(sample.values,8,command.values,1,length(command))
            sample[10] = reference.z
            sample[11] = k == lastindex(clock)-1 ? 0.0 : 1.0
            sample[12] = duration
            require_ok(publish!(writer,sample,k,t))
            yield()
        end
        result = lockstep(DroneExperiment.REGISTRY,clock,settings,
                          DroneExperiment.make_plant,DroneExperiment.make_controller,
                          "";mode=:mil,telemetry=observe)
        println("MIL complete: $(size(result.samples,2)) samples. Dashboard remains available.")
        # Keep the monitor open so the dashboard retains its final trajectory.
        while true
            sleep(1)
        end
    finally
        stop[] = true
        wait(monitor_task)
        SRTMonitor.close_monitor!(monitor)
        close!(trace)
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    Base.exit_on_sigint(false)
    try
        run_live_mil()
    catch error
        error isa InterruptException || rethrow()
    end
end
