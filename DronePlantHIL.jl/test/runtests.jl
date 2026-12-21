using Test
using DronePlantHIL
import DronePlant as DP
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
    "DronePlantHILTest-$(getpid())-$(time_ns()).csv",
)

@testset "DronePlantHIL adapter" begin
    thrust_io = MemoryIO(["T1", "T2"], String[])
    state_io = MemoryIO(String[], ["Y", "Z", "Theta", "Vy", "Vz", "Omega"])
    logfile = test_logfile()
    config = SS.SystemConfig(
        10,
        [
            SS.IOConfig(:can_thrust, thrust_io, 16, SS.IO_MODE_READONLY),
            SS.IOConfig(:can_state, state_io, 16, SS.IO_MODE_WRITEONLY),
        ],
        logfile,
    )
    runtime = SS.SystemRuntime(config, SS.StopSignal(), DronePlantSystem())
    runtime.inputs["can_thrust.T1"] = 4.0
    runtime.inputs["can_thrust.T2"] = 5.0
    SS.control_step!(
        runtime.system,
        runtime.inputs,
        runtime.outputs,
        runtime.params,
        0.01,
    )
    direct = DP.init_integrator(
        thrust=DP.ThrustInput(T1=4.0, T2=5.0),
        parameters=DP.DroneParameters(),
        dt=0.001,
    )
    for _ in 1:10
        DP.step!(direct)
    end
    @test runtime.system.integrator.p isa DP.DroneModel
    @test runtime.outputs["can_state.Y"] ≈ direct.u.y atol=1e-12
    @test runtime.outputs["can_state.Z"] ≈ direct.u.z atol=1e-12
    @test runtime.outputs["can_state.Theta"] ≈ direct.u.theta atol=1e-12
    @test runtime.outputs["can_state.Vy"] ≈ direct.u.vy atol=1e-12
    @test runtime.outputs["can_state.Vz"] ≈ direct.u.vz atol=1e-12
    @test runtime.outputs["can_state.Omega"] ≈ direct.u.omega atol=1e-12
    @test all(isfinite, runtime.outputs.values)

    @test SS.valid_monitor_parameters(runtime.system, runtime.params)
    runtime.params["m"] = -1.0
    @test !SS.valid_monitor_parameters(runtime.system, runtime.params)
    SS.parameters_updated!(runtime.system, runtime.params)
    @test runtime.params["m"] == 1.0
    @test runtime.params["parameter_fault"] == 1.0

    runtime.inputs["can_thrust.T1"] = Inf
    SS.control_step!(
        runtime.system,
        runtime.inputs,
        runtime.outputs,
        runtime.params,
        0.01,
    )
    @test isfinite(runtime.outputs["can_state.Z"])

    runtime.inputs["can_thrust.T1"] = 9.81 / 2
    runtime.inputs["can_thrust.T2"] = 9.81 / 2
    hil_step!(runtime, 0.01)
    @test @allocated(hil_step!(runtime, 0.01)) == 0

    close(runtime.logger.filehandle)
    rm(logfile; force=true)
end

@testset "TCP monitor configuration" begin
    cfg = DronePlantHIL.PlantHILConfig()
    monitor = DronePlantHIL._monitor_config(cfg)
    @test cfg.dt_ms == 10
    @test (monitor.in_port, monitor.out_port) == (9100, 9101)
    @test monitor.batch_size == 1
    @test DronePlantHIL._monitor_config(DronePlantHIL.PlantHILConfig(monitor=false)) === nothing
end
