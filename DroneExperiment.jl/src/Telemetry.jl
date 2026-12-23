# Offline observations are paired at the deterministic experiment boundary.
# The model runtime knows nothing about either service. The monitor polls
# the trace group in its own task; the logger drains the completed history.
function with_telemetry(run, registry, clock, dt, logdir; logfile=nothing, monitor_port=0)
    logfile === nothing && monitor_port == 0 && return run(nothing)
    0 <= monitor_port <= 65535 || throw(ArgumentError("monitor port"))
    path = if logfile !== nothing
        basename(logfile) == logfile && endswith(logfile, ".csv") ||
            throw(ArgumentError("expected a CSV basename"))
        mkpath(logdir)
        file = joinpath(logdir, logfile)
        any(f -> ispath(f) || islink(f), (file, file*".index")) && error("log exists")
        file
    end
    lookup(name) = only(g for g in registry.groups if g.name == name)
    x, u = lookup(:plant_state), lookup(:controller_command)
    names, units = ["Time", x.names..., u.names...], ["s", x.units..., u.units...]
    schema = SignalRegistry([SignalGroup(:trace, :coordinator, names, units)])
    bus = LocalSignalBus(schema; capacity=isnothing(path) ? 1 : length(clock))
    writer, reader = bind_writer(bus, :trace, :coordinator), bind_reader(bus, :trace)
    frame = SignalBuffer(writer)
    mon = nothing
    task = nothing
    stop = Threads.Atomic{Bool}(false)
    try
        if monitor_port > 0
            period = round(Int, dt*1000)
            period > 0 && isapprox(dt*1000, period) || throw(ArgumentError("V2 needs whole ms"))
            mon = SRTMonitor.serve(reader; out_port=monitor_port, period_ms=period,
                                  batch_size=1, metadata=Dict(n=>(unit=v,) for (n,v) in zip(names,units)))
            task = @async SRTMonitor.run_monitor!(mon, reader; stop=()->stop[],
                                                 period_ns=UInt64(period*1_000_000))
        end
        result = run() do k, t, state, command
            frame[1] = t
            copyto!(frame.values, 2, state.values, 1, length(state))
            copyto!(frame.values, 2+length(state), command.values, 1, length(command))
            require_ok(publish!(writer, frame, k, t))
        end
        if path !== nothing
            report = SRTLogger.record_history!(bind_reader(bus,:trace), path, length(clock))
            report.complete || error("incomplete trace: $report")
        end
        result
    finally
        stop[] = true
        try
            isnothing(task) || wait(task)
        finally
            isnothing(mon) || SRTMonitor.close_monitor!(mon)
            close!(bus)
        end
    end
end
