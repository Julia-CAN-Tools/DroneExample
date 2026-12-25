# Device-free, single-clock model-in-the-loop source for Studio.
# This exercises model adapters and V2 telemetry, not worker scheduling.
using DroneExperiment, SystemSimulator
import DronePlant as DP, DroneController as DC, SRTMonitor

function studio_mil(; duration=120.0, port=9101)
    dt = 0.01
    plant = DP.DroneParameters()
    reference = DC.DroneReference(y=1.0,z=5.0)
    controller = DC.DroneControllerParams(m=plant.m,g=plant.g,d=plant.d)
    settings = (;dt,plant,reference,controller,initial_state=DP.DroneState())
    model = DroneExperiment.make_plant(settings)
    feedback = DroneExperiment.make_controller(settings)
    x,u = DroneExperiment.REGISTRY.groups
    state,command = SignalBuffer(x),SignalBuffer(u)
    copyto!(state.values,settings.initial_state)
    names = ["elapsed",x.names...,u.names...,"z_ref","running","duration"]
    units = ["s",x.units...,u.units...,"m","1","s"]
    trace = LocalSignalBus(SignalRegistry([SignalGroup(:trace,:demo,names,units)]))
    writer = bind_writer(trace,:trace,:demo)
    reader = bind_reader(trace,:trace)
    sample,scratch = SignalBuffer(writer),SignalBuffer(reader)
    monitor = SRTMonitor.serve(reader;out_port=port,period_ms=10,
        metadata=Dict(n=>(unit=v,) for (n,v) in zip(names,units)))
    try
        println("Single-clock MIL waiting for Studio on port $port")
        flush(stdout)
        while monitor.session[] == 0
            sleep(.05)
        end
        steps = round(Int,duration/dt)
        deadline = time_ns()
        for k in 0:steps
            SystemSimulator.control_step!(feedback,state,command,nothing,dt)
            sample[1] = k*dt
            copyto!(sample.values,2,state.values,1,length(state))
            copyto!(sample.values,8,command.values,1,length(command))
            sample[10] = reference.z
            sample[11] = k == steps ? 0.0 : 1.0
            sample[12] = steps*dt
            require_ok(publish!(writer,sample,k,k*dt))
            SRTMonitor.stream!(monitor,reader,scratch)
            k == steps && break
            SystemSimulator.control_step!(model,command,state,nothing,dt)
            deadline = max(deadline+UInt64(10_000_000),time_ns())
            sleep(max(0.,(Int(deadline)-Int(time_ns()))/1e9))
        end
        println("Completed $(steps+1) steps. Final z = $(state[2]) m.")
        flush(stdout)
        session = monitor.session[]
        while true
            sleep(.1)
            if session != monitor.session[]
                session = monitor.session[]
                SRTMonitor.stream!(monitor,reader,scratch)
            end
        end
    finally
        SRTMonitor.close_monitor!(monitor)
        close!(trace)
    end
end

if abspath(PROGRAM_FILE)==@__FILE__
    Base.exit_on_sigint(false)
    studio_mil()
end
