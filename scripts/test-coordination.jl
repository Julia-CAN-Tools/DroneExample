# Offline integration only. No SocketCAN drivers or dashboard server.
using Test, Sockets
const ROOT = dirname(@__DIR__)
for project in ("DroneControllerHIL.jl", "DronePlantHIL.jl/bonitoapp")
    pushfirst!(LOAD_PATH, joinpath(ROOT,project))
end
import DroneControllerHIL as Controller
import DronePlantHIL as Plant
import SystemSimulator as SS
using SRTBonito
include(joinpath(ROOT,"DronePlantHIL.jl","bonitoapp","app.jl"))

# Use the exact MIL simulation without loading its plotting backend.
module Reference
import DroneController as DC
import DronePlant as DP
include("../DroneMIL.jl/src/simulation.jl")
end

struct MemoryIO <: SS.AbstractIO
    inputs::Vector{String}
    outputs::Vector{String}
end
SS.raw_payload_type(::Type{MemoryIO}) = Nothing
SS.input_signal_names(io::MemoryIO) = io.inputs
SS.output_signal_names(io::MemoryIO) = io.outputs

function fixture(e)
    state = ["Y","Z","Theta","Vy","Vz","Omega"]
    thrust = ["T1","T2"]
    plant = e.name == :plant
    rx,tx = plant ? ((:can_thrust,thrust),(:can_state,state)) :
                    ((:can_state,state),(:can_thrust,thrust))
    ios = [SS.IOConfig(rx[1],MemoryIO(rx[2],String[]),16,SS.IO_MODE_READONLY),
           SS.IOConfig(tx[1],MemoryIO(String[],tx[2]),16,SS.IO_MODE_WRITEONLY)]
    model = plant ? Plant.DronePlantSystem(coordinated=true) :
                    Controller.DroneControllerSystem(coordinated=true)
    path = joinpath(ROOT,"logs","coordination-$(time_ns()).csv")
    monitor = SS.MonitorConfig("127.0.0.1",e.param_port,e.stream_port)
    SS.SystemRuntime(SS.SystemConfig(10,ios,path,monitor),SS.StopSignal(),model)
end

function step!(r)
    SS.control_step!(r.system,r.inputs,r.outputs,r.params,0.01)
end

function monitor!(r)
    m = r.monitor
    for side in (:in,:out)
        push!(m.tasks,Threads.@spawn SS._monitor_accept_loop!(m,side))
    end
    push!(m.tasks,Threads.@spawn SS.monitor_reader_loop(m,r.stop_signal))
    push!(m.tasks,Threads.@spawn SS.monitor_writer_loop(m,r.stop_signal))
end

function tick!(r)
    SS.apply_monitor_params!(r)
    step!(r)
    SS._finish_request!(r,0x01)
    SS.publish_monitor_snapshot!(r)
    r.timestamp += 0.01
    r.step_count[] += 1
end

@testset "Drone experiments without CAN" begin
    listeners = [listen(ip"127.0.0.1",0) for _ in 1:4]
    ports = [Int(getsockname(s)[2]) for s in listeners]
    foreach(close,listeners)
    endpoints = [EndpointConfig(name=e.name,param_port=ports[2i-1],stream_port=ports[2i],
                                ready_when=e.ready_when,stopped_when=e.stopped_when)
                 for (i,e) in enumerate(config.endpoints)]
    co = ExperimentCoordinator(endpoints,ExperimentConfig(timeout=5,stale_after=3))
    p,c = fixture.(endpoints)
    running = Ref(false)
    fresh = Ref(true)
    task = nothing
    try
        ref = Reference.simulate(reference=Reference.DC.DroneReference(y=0,z=5),
                                 duration=0.5,dt=0.01)
        for r in (p,c)
            step!(r)
            @test r.params["running"] == 0
        end
        for id in 1:2
            for r in (p,c)
                r.params["requested_id"] = id
                r.params["reset"] = 1
                step!(r)
                @test r.params["ready"] == 1
                @test r.params["experiment_id"] == id
                r.params["start_cmd"] += 1
            end
            @test c.params["input_fresh"] == 0
            for i in 1:50
                copyto!(c.inputs.values,p.outputs.values)
                c.io_states[1].input_seq[] += 2
                step!(c)
                copyto!(p.inputs.values,c.outputs.values)
                step!(p)
                @test c.outputs["can_thrust.T1"] ≈ ref.T1[i] atol=1e-9
                @test p.outputs["can_state.Z"] ≈ ref.z[i+1] atol=1e-9
            end
            for r in (c,p)
                r.params["stop_cmd"] += 1
                step!(r)
            end
            @test all(iszero,c.outputs.values)
        end

        foreach(monitor!,(p,c))
        running[] = true
        task = @async while running[]
            fresh[] && (c.io_states[1].input_seq[] += 2)
            tick!(c)
            tick!(p)
            sleep(0.01)
        end
        SRTBonito.ensure_connected!(co)
        @test timedwait(() -> all(x -> connection_health(x).fresh,values(co.clients)),10) == :ok
        @test coordinate!(co,:reset)
        @test co.status == :Ready
        @test all(x -> isempty(get_history(x,"elapsed")),values(co.clients))
        @test p.outputs["can_state.Z"] == 0
        @test c.params["input_fresh"] == 1
        @test coordinate!(co,:start; patches=Dict(:controller=>Dict("z_ref"=>3.0)))
        @test c.params["z_ref"] == 3
        @test p.params["experiment_id"] == c.params["experiment_id"] == co.id
        # Advance only the plant clock to the common deadline.
        p.system.lifecycle.elapsed = p.params["duration"]
        @test timedwait(() -> get_latest(co.clients[:plant],"running") == 0,2) == :ok
        SRTBonito.supervise!(co)
        @test co.status == :Finished
        @test all(iszero,c.outputs.values)
        @test coordinate!(co,:start)
        fresh[] = false
        @test timedwait(() -> get_latest(co.clients[:controller],"faulted") == 1,2) == :ok
        SRTBonito.supervise!(co)
        @test co.status == :Faulted
        @test p.params["running"] == 0
        @test all(iszero,c.outputs.values)
        fresh[] = true
        @test !coordinate!(co,:start;patches=Dict(:controller=>Dict("kp_z"=>-1.0)))
        @test coordinate!(co,:start)
        # Simulate a silent telemetry channel while both sockets remain open.
        co.clients[:plant].received_ns = time_ns() - UInt64(4_000_000_000)
        SRTBonito.supervise!(co)
        @test co.status == :Faulted
        @test all(iszero,c.outputs.values)
        @test coordinate!(co,:start)
        close!(co.clients[:controller])
        @test timedwait(() -> c.params["faulted"] == 1,2) == :ok
        @test all(iszero,c.outputs.values)
        SRTBonito.supervise!(co)
        @test co.status == :Unconfirmed
        @test p.params["running"] == 0
        SRTBonito.ensure_connected!(co)
        @test timedwait(() -> connection_health(co.clients[:controller]).fresh,5) == :ok
        SRTBonito.supervise!(co)
        @test co.status == :Faulted
        @test all(iszero,c.outputs.values)
    finally
        close!(co)
        running[] = false
        isnothing(task) || wait(task)
        for r in (p,c)
            SS.close_monitor!(r.monitor)
            close(r.logger.filehandle)
            rm(r.config.logfile;force=true)
        end
    end
end
