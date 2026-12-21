Base.@kwdef struct ControllerHILConfig
    state_interface::String = "vcan2"
    thrust_interface::String = "vcan0"
    dt_ms::Int = 10
    logfile::String = joinpath(
        @__DIR__,
        "..",
        "..",
        "logs",
        "DroneControllerHILLog.csv",
    )
    coordinated::Bool = true
    monitor::Bool = true
    monitor_host::String = "0.0.0.0"
    parameter_port::Int = 9300
    stream_port::Int = 9301
    watchdog_timeout::Float64 = 0.05
end

function _monitor_config(config::ControllerHILConfig)
    config.monitor || return nothing
    return SS.MonitorConfig(config.monitor_host, config.parameter_port, config.stream_port;
        batch_size=1,
        metadata=Dict(
            "elapsed" => (unit="s",),
            "duration" => (unit="s",),
            "thrust_limit" => (unit="N",),
        ),
    )
end

function build_runtime(config::ControllerHILConfig=ControllerHILConfig())
    mkpath(dirname(config.logfile))
    rx_io = SS.CanIO(
        CI.SocketCanDriver(config.state_interface),
        STATE_OUTPUT_MESSAGES,
        typeof(STATE_OUTPUT_MESSAGES[1])[],
    )
    tx_io = SS.CanIO(
        CI.SocketCanDriver(config.thrust_interface),
        typeof(THRUST_CMD_MESSAGES[1])[],
        deepcopy(THRUST_CMD_MESSAGES),
    )
    io_configs = [
        SS.IOConfig(:can_state, rx_io, 256, SS.IO_MODE_READONLY),
        SS.IOConfig(:can_thrust, tx_io, 256, SS.IO_MODE_WRITEONLY),
    ]
    monitor = _monitor_config(config)
    runtime = SS.SystemRuntime(
        SS.SystemConfig(config.dt_ms, io_configs, config.logfile, monitor),
        SS.StopSignal(),
        DroneControllerSystem(
            coordinated=config.coordinated,
            watchdog_timeout=config.watchdog_timeout,
        ),
    )
    return (; runtime, rx_io, tx_io)
end

function safe_shutdown!(
    runtime,
    config::ControllerHILConfig=ControllerHILConfig(),
)
    prepare_safe_output!(runtime.system, runtime.outputs)
    SS.stop!(runtime)

    driver = CI.SocketCanDriver(config.thrust_interface)
    try
        zero_io = SS.CanIO(
            driver,
            typeof(THRUST_CMD_MESSAGES[1])[],
            deepcopy(THRUST_CMD_MESSAGES),
        )
        SS.encode_and_write!(
            zero_io,
            Dict{String,Float64}("T1" => 0.0, "T2" => 0.0),
        )
    finally
        CI.close(driver)
    end
    return nothing
end

function run!(config::ControllerHILConfig=ControllerHILConfig())
    built = build_runtime(config)
    runtime = built.runtime
    @info "Starting DroneControllerHIL" dt_ms=config.dt_ms parameter_port=config.parameter_port stream_port=config.stream_port
    SS.start!(runtime)
    try
        while !SS.stop_requested(runtime.stop_signal)
            sleep(1.0)
        end
    catch error
        error isa InterruptException || rethrow(error)
    finally
        try
            safe_shutdown!(runtime, config)
        catch error
            @error "Failed to publish final zero-thrust command" exception=(error, catch_backtrace())
            rethrow(error)
        end
    end
    return runtime
end
