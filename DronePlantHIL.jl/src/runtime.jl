Base.@kwdef struct PlantHILConfig
    thrust_interface::String = "vcan0"
    state_interface::String = "vcan2"
    dt_ms::Int = 10
    logfile::String = joinpath(
        @__DIR__,
        "..",
        "..",
        "logs",
        "DronePlantHILLog.csv",
    )
    coordinated::Bool = true
    monitor::Bool = true
    monitor_host::String = "0.0.0.0"
    parameter_port::Int = 9100
    stream_port::Int = 9101
end

function _monitor_config(config::PlantHILConfig)
    config.monitor || return nothing
    return SS.MonitorConfig(config.monitor_host, config.parameter_port, config.stream_port;
        batch_size=1,
        metadata=Dict(
            "elapsed" => (unit="s",),
            "duration" => (unit="s",),
            "m" => (unit="kg",),
        ),
    )
end

function build_runtime(config::PlantHILConfig=PlantHILConfig())
    mkpath(dirname(config.logfile))
    rx_io = SS.CanIO(
        CI.SocketCanDriver(config.thrust_interface),
        THRUST_CMD_MESSAGES,
        typeof(THRUST_CMD_MESSAGES[1])[],
    )
    tx_io = SS.CanIO(
        CI.SocketCanDriver(config.state_interface),
        typeof(STATE_OUTPUT_MESSAGES[1])[],
        deepcopy(STATE_OUTPUT_MESSAGES),
    )
    io_configs = [
        SS.IOConfig(:can_thrust, rx_io, 256, SS.IO_MODE_READONLY),
        SS.IOConfig(:can_state, tx_io, 256, SS.IO_MODE_WRITEONLY),
    ]
    monitor = _monitor_config(config)
    runtime = SS.SystemRuntime(
        SS.SystemConfig(config.dt_ms, io_configs, config.logfile, monitor),
        SS.StopSignal(),
        DronePlantSystem(coordinated=config.coordinated),
    )
    return (; runtime, rx_io, tx_io)
end

function run!(config::PlantHILConfig=PlantHILConfig())
    built = build_runtime(config)
    runtime = built.runtime
    @info "Starting DronePlantHIL" dt_ms=config.dt_ms parameter_port=config.parameter_port stream_port=config.stream_port
    SS.start!(runtime)
    try
        while !SS.stop_requested(runtime.stop_signal)
            sleep(1.0)
        end
    catch error
        error isa InterruptException || rethrow(error)
    finally
        SS.stop!(runtime)
    end
    return runtime
end
