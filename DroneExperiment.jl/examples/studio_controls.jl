# Standalone local simulator. No TCP monitor, CAN or physical command path.
using DroneExperiment, SystemSimulator
import DronePlant as DP, DroneController as DC
push!(LOAD_PATH, normpath(joinpath(@__DIR__, "../../../SRTCore/UI/SRTGateway.jl")))
using SRTGateway, JSON

function interactive_drone(; seconds=120, port=8073)
    dt = .01
    plant = DP.DroneParameters()
    reference = DC.DroneReference(y=1.,z=5.)
    controller = DC.DroneControllerParams(m=plant.m,g=plant.g,d=plant.d)
    initial_state = DP.DroneState()
    settings = (;dt,plant,reference,controller,initial_state)
    model = DroneExperiment.make_plant(settings)
    feedback = DroneExperiment.make_controller(settings)
    x,u = DroneExperiment.REGISTRY.groups
    state,command = SignalBuffer(x),SignalBuffer(u)
    profile = JSON.parsefile(joinpath(@__DIR__,"studio.json");dicttype=Dict{String,Any})
    names = ["elapsed",x.names...,u.names...,"z_ref","duration"]
    signals = [(;name,unit=profile["units"][name],id) for (id,name) in enumerate(names)]
    function sample(k)
        if k==0
            DP.reset!(model.integrator,initial_state;time=0.)
            copyto!(state.values,initial_state)
        else
            SystemSimulator.control_step!(model,command,state,nothing,dt)
        end
        SystemSimulator.control_step!(feedback,state,command,nothing,dt)
        Float64[k*dt,state.values...,command.values...,reference.z,seconds]
    end
    simulation = SRTGateway.LocalSimulation(;sample,signals,steps=round(Int,seconds/dt))
    SRTGateway.serve(profile;port,simulation)
end

Base.exit_on_sigint(false)
interactive_drone()
