using Test, DroneExperiment
import DroneController as DC
import DronePlant as DP
# Compare against the independent direct-integration test oracle.
include("reference_trajectory.jl")
@testset "Drone trajectory" begin
    for dt in (0.001,0.01), options in ((;),(;reference=DC.DroneReference(y=0.,z=0.)),
                                       (;initial_state=DP.DroneState(y=0.1,theta=0.2)))
        ref = simulate(;duration=0.2,dt,options...)
        result = DroneExperiment.simulate(;duration=0.2,dt,options...)
        @test result.time == ref.time
        @test result.samples == permutedims(hcat(ref.y,ref.z,ref.theta,ref.vy,ref.vz,ref.omega,ref.T1,ref.T2))
    end
    @test DroneExperiment.simulate(mode=:sil,duration=0.2) ==
          DroneExperiment.simulate(duration=0.2)
end

@testset "Offline CAN" begin
    result = DroneExperiment.simulate(mode=:offline_can,duration=0.2,dt=0.01)
    @test all(isfinite,result.samples)
    @test size(result.samples,2) == 21
    @test_throws ArgumentError DroneExperiment.simulate(mode=:physical)
end

using SystemSimulator
import SRTCANGateway
struct TestWire
    incoming::Channel{Any}
    outgoing::Channel{Any}
end
SRTCANGateway.send_frame!(device::TestWire,frame) = put!(device.outgoing,frame)
SRTCANGateway.read_frame!(device::TestWire) = isready(device.incoming) ? take!(device.incoming) : nothing

@testset "independent model and gateway services" begin
    plant_bus = DroneExperiment.create_session(:plant)
    controller_bus = DroneExperiment.create_session(:controller)
    models = (DroneExperiment.attach_session(:plant,plant_bus.path,plant_bus.session),
              DroneExperiment.attach_session(:controller,controller_bus.path,controller_bus.session))
    gateways = (DroneExperiment.attach_session(:plant,plant_bus.path,plant_bus.session),
                DroneExperiment.attach_session(:controller,controller_bus.path,controller_bus.session))
    state_frames, command_frames = Channel{Any}(1024), Channel{Any}(1024)
    plant_wire = TestWire(command_frames,state_frames)
    controller_wire = TestWire(state_frames,command_frames)
    stop = Ref(false)
    tasks = Task[]
    try
        plant_tx,plant_rx = DroneExperiment.gateway_routes(gateways[1],:plant)
        controller_tx,controller_rx = DroneExperiment.gateway_routes(gateways[2],:controller)
        plant = DroneExperiment.build_model(models[1],:plant)
        controller = DroneExperiment.build_model(models[2],:controller)
        # Compile model ticks before running the independent periodic tasks.
        for runtime in (plant,controller)
            submit!(runtime,Request(runtime.bus.session,runtime.target,1,:start))
            tick!(runtime,0,0.;expected=nothing,allow_missing=true)
        end
        push!(tasks,@async SRTCANGateway.run_gateway!(plant_tx,plant_rx,plant_wire;stop=()->stop[]))
        push!(tasks,@async SRTCANGateway.run_gateway!(controller_tx,controller_rx,controller_wire;stop=()->stop[]))
        push!(tasks,@async SystemSimulator.run!(plant;stop=()->stop[]))
        push!(tasks,@async SystemSimulator.run!(controller;stop=()->stop[]))
        reader = bind_reader(plant_bus,:controller_command_rx)
        sample = SignalBuffer(reader)
        @test timedwait(10.;pollint=0.01) do
            status = read_snapshot!(sample,reader).status
            status in (SNAPSHOT_OK,UNCHANGED) && any(>(0),sample.values)
        end == :ok
    finally
        stop[] = true
        try
            foreach(wait,tasks)
        finally
            foreach(close!,models)
            foreach(close!,gateways)
            close!(controller_bus)
            close!(plant_bus)
        end
    end
end

@testset "application paired history" begin
    registry = SignalRegistry([SignalGroup(:plant_state,:plant,["x"],["m"]),
                               SignalGroup(:controller_command,:model,["u"],["N"])])
    mktempdir() do dir
        DroneExperiment.with_telemetry(registry,[0.,0.01],0.01,dir;logfile="trace.csv") do observe
            x,u = SignalBuffer(["x"]),SignalBuffer(["u"])
            for k in 0:1
                x[1],u[1] = k,2k
                observe(k,0.01k,x,u)
            end
        end
        @test readlines(joinpath(dir,"trace.csv")) == ["Time,x,u","0.0,0.0,0.0","0.01,1.0,2.0"]
        @test_throws ArgumentError DroneExperiment.with_telemetry(identity,registry,[0.],0.01,dir;logfile="../bad.csv")
    end
end
