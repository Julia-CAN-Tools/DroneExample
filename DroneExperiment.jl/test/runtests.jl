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
        @test result.samples[:,1] == [ref.y[1],ref.z[1],ref.theta[1],ref.vy[1],
                                      ref.vz[1],ref.omega[1],ref.T1[1],ref.T2[1]]
        command = DC.ThrustCommand()
        for v in eachcol(result.samples)
            state = (y=v[1],z=v[2],theta=v[3],vy=v[4],vz=v[5],omega=v[6])
            DC.control!(command,state,get(options,:reference,DC.DroneReference(y=1.,z=5.)),
                        DC.DroneControllerParams())
            @test (command.T1,command.T2) == (v[7],v[8])
        end
        @test all(diff(Int.(result.releases)) .> 0)
        @test all(isfinite,result.samples)
    end
    sil = DroneExperiment.simulate(mode=:sil,duration=0.2)
    @test size(sil.samples) == (8,201)
    @test all(isfinite,sil.samples)
    @test all(diff(Int.(sil.releases)) .> 0)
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
            tick!(runtime,0,0.;allow_missing=true)
        end
        push!(tasks,@async SRTCANGateway.run_gateway!(plant_tx,plant_rx,plant_wire;stop=()->stop[]))
        push!(tasks,@async SRTCANGateway.run_gateway!(controller_tx,controller_rx,controller_wire;stop=()->stop[]))
        push!(tasks,@async SystemSimulator.run!(plant;stop=()->stop[]))
        push!(tasks,@async SystemSimulator.run!(controller;stop=()->stop[]))
        for session in (plant_bus,controller_bus)
            push!(tasks,@async run_telemetry!(session;stop=()->stop[]))
        end
        reader = bind_reader(plant_bus.telemetry,:controller_command_rx)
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
    logdir = normpath(joinpath(@__DIR__,"../../logs"))
    mkpath(logdir)
    name = basename(tempname(logdir))*".csv"
    path = joinpath(logdir,name)
    try
        result = DroneExperiment.simulate(;duration=0.02,dt=0.01,logfile=name)
        rows = readlines(path)
        @test first(rows) == "Time,y,z,theta,vy,vz,omega,T1,T2"
        @test length(rows) == 4
        for i in 1:3
            @test parse.(Float64,split(rows[i+1],',')) == [result.time[i];result.samples[:,i]]
        end
        @test_throws ArgumentError DroneExperiment.simulate(;logfile="../bad.csv")
    finally
        rm(path;force=true)
        rm(path*".index";force=true)
    end
end
