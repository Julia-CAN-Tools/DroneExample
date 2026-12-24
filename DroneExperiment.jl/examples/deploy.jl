# Each invocation runs one process. The session owner must remain alive
# until all model and service processes have been stopped.
using SystemSimulator
if !isempty(ARGS) && ARGS[1] == "model"
    include("model.jl")
    const App = DeploymentModel
else
    include("services.jl")
    const App = DeploymentServices
end
if !isempty(ARGS) && ARGS[1] == "logger"
    import SRTLogger
elseif !isempty(ARGS) && ARGS[1] == "monitor"
    import SRTMonitor
end

function main(args)
    length(args) >= 2 || error("usage: deploy.jl session|model|gateway|logger|monitor plant|controller [path session ...]")
    service, role = args[1], Symbol(args[2])
    if service == "session"
        length(args) == 2 || error("usage: session ROLE")
        bus = App.create_session(role)
        try
            println("Bus path: ",bus.path)
            println("Session: ",bus.session)
            println("Schema: ",bus.registry.schema_id)
            for (i,g) in enumerate(bus.registry.groups)
                println(g.name," group=",i," width=",length(g.names)," path=",control_path(bus,i))
            end
            flush(stdout)
            # The session owner is the sole telemetry relay for this host.
            require_ok(run_telemetry!(bus))
        finally
            close!(bus)
            println("Staging drops in group order: ",telemetry_drops(bus))
        end
        return
    end
    length(args) >= 4 || error("provide the path and session printed by the session process")
    attach = service in ("logger","monitor") ? App.attach_history : App.attach_session
    bus = attach(role,args[3],parse(UInt64,args[4]))
    try
        if service == "model"
            length(args) == 4 || error("usage: model ROLE PATH SESSION")
            App.run_model!(bus,role)
        elseif service == "gateway"
            # Physical CAN is always explicit. Without the flag open_can
            # checks that the exact interface is a kernel vcan device.
            extra = args[5:end]
            physical = "--physical" in extra
            interfaces = filter(!=("--physical"),extra)
            1 <= length(interfaces) <= 2 || error("usage: gateway ROLE PATH SESSION TX [RX] [--physical]")
            App.run_gateway!(bus,role;interface=interfaces[1],
                             receive_interface=last(interfaces),physical)
        elseif service == "logger"
            length(args) == 6 || error("usage: logger ROLE PATH SESSION GROUP FILE.csv")
            basename(args[6]) == args[6] && endswith(args[6],".csv") || error("expected a CSV basename")
            logdir = normpath(joinpath(@__DIR__,"../../logs"))
            mkpath(logdir)
            path = joinpath(logdir,args[6])
            any(ispath,(path,path*".index")) && error("log exists")
            println(SRTLogger.run_logger!(bind_reader(bus,Symbol(args[5])),path))
        elseif service == "monitor"
            length(args) == 6 || error("usage: monitor ROLE PATH SESSION GROUP PORT")
            reader = bind_reader(bus,Symbol(args[5]))
            mon = SRTMonitor.serve(reader;out_port=parse(Int,args[6]),period_ms=10,batch_size=1)
            try
                SRTMonitor.run_monitor!(mon,reader)
            finally
                SRTMonitor.close_monitor!(mon)
            end
        else
            error("unknown service: $service")
        end
    finally
        close!(bus)
    end
end

# Allow Ctrl-C to execute each service's finally block.
Base.exit_on_sigint(false)
try
    main(ARGS)
catch error
    error isa InterruptException || rethrow()
end
