using Test
using DroneControllerHIL
import DroneController as DC
import SystemSimulator as SS

struct MemoryIO <: SS.AbstractIO
    inputs::Vector{String}
    outputs::Vector{String}
end

SS.raw_payload_type(::Type{MemoryIO}) = Nothing
SS.input_signal_names(io::MemoryIO) = copy(io.inputs)
SS.output_signal_names(io::MemoryIO) = copy(io.outputs)

function hil_step!(runtime, dt)
    SS.control_step!(
        runtime.system,
        runtime.inputs,
        runtime.outputs,
        runtime.params,
        dt,
    )
    return nothing
end

test_logfile() = joinpath(
    @__DIR__,
    "..",
    "..",
    "logs",
    "DroneControllerHILTest-$(getpid())-$(time_ns()).csv",
)

@testset "Sequence watchdog" begin
    watchdog = SequenceWatchdog(0.05)
    DroneControllerHIL.observe!(watchdog, UInt64(0), 0.0)
    @test !DroneControllerHIL.is_fresh(watchdog, 0.0)
    DroneControllerHIL.observe!(watchdog, UInt64(2), 0.01)
    @test DroneControllerHIL.is_fresh(watchdog, 0.05)
    @test !DroneControllerHIL.is_fresh(watchdog, 0.07)
end

@testset "DroneControllerHIL safety adapter" begin
    state_io = MemoryIO(
        ["Y", "Z", "Theta", "Vy", "Vz", "Omega"],
        String[],
    )
    thrust_io = MemoryIO(String[], ["T1", "T2"])
    logfile = test_logfile()
    config = SS.SystemConfig(
        10,
        [
            SS.IOConfig(:can_state, state_io, 16, SS.IO_MODE_READONLY),
            SS.IOConfig(:can_thrust, thrust_io, 16, SS.IO_MODE_WRITEONLY),
        ],
        logfile,
    )
    runtime = SS.SystemRuntime(
        config,
        SS.StopSignal(),
        DroneControllerSystem(),
    )
    runtime.inputs["can_state.Y"] = 0.3
    runtime.inputs["can_state.Z"] = 1.2
    runtime.inputs["can_state.Theta"] = 0.05
    runtime.inputs["can_state.Vy"] = 0.1
    runtime.inputs["can_state.Vz"] = -0.2
    runtime.inputs["can_state.Omega"] = 0.04
    runtime.io_states[1].input_seq[] = UInt64(2)
    SS.control_step!(
        runtime.system,
        runtime.inputs,
        runtime.outputs,
        runtime.params,
        0.01,
    )
    direct_measurement = DC.DroneMeasurement(
        y=0.3,
        z=1.2,
        theta=0.05,
        vy=0.1,
        vz=-0.2,
        omega=0.04,
    )
    direct_reference = DC.DroneReference(y=0.0, z=5.0)
    direct_command = DC.control(
        direct_measurement,
        direct_reference,
        runtime.system.parameters,
    )
    @test runtime.system.parameters isa DC.DroneControllerParams
    @test runtime.outputs["can_thrust.T1"] == direct_command.T1
    @test runtime.outputs["can_thrust.T2"] == direct_command.T2

    for _ in 1:6
        SS.control_step!(
            runtime.system,
            runtime.inputs,
            runtime.outputs,
            runtime.params,
            0.01,
        )
    end
    @test runtime.outputs["can_thrust.T1"] == 0.0
    @test runtime.outputs["can_thrust.T2"] == 0.0

    runtime.io_states[1].input_seq[] = UInt64(4)
    SS.control_step!(
        runtime.system,
        runtime.inputs,
        runtime.outputs,
        runtime.params,
        0.01,
    )
    @test runtime.outputs["can_thrust.T1"] > 0.0

    @test SS.valid_monitor_parameters(runtime.system, runtime.params)
    runtime.params["m"] = -1.0
    @test !SS.valid_monitor_parameters(runtime.system, runtime.params)
    SS.parameters_updated!(runtime.system, runtime.params)
    @test runtime.params["m"] == 1.0
    @test runtime.params["parameter_fault"] == 1.0

    SS.control_step!(
        runtime.system,
        runtime.inputs,
        runtime.outputs,
        runtime.params,
        0.0,
    )
    @test runtime.params["faulted"] == 1.0
    @test runtime.outputs["can_thrust.T1"] == 0.0
    @test runtime.outputs["can_thrust.T2"] == 0.0

    prepare_safe_output!(runtime.system, runtime.outputs)
    @test all(iszero, runtime.outputs.values)

    runtime.params["start_cmd"] += 1.0
    runtime.io_states[1].input_seq[] += UInt64(2)
    hil_step!(runtime, 0.01)
    runtime.io_states[1].input_seq[] += UInt64(2)
    @test @allocated(hil_step!(runtime, 0.01)) == 0

    close(runtime.logger.filehandle)
    rm(logfile; force=true)
end

@testset "TCP monitor configuration" begin
    cfg = DroneControllerHIL.ControllerHILConfig()
    monitor = DroneControllerHIL._monitor_config(cfg)
    @test cfg.dt_ms == 10
    @test (monitor.in_port, monitor.out_port) == (9300, 9301)
    @test monitor.batch_size == 1
    @test DroneControllerHIL._monitor_config(DroneControllerHIL.ControllerHILConfig(monitor=false)) === nothing
end
