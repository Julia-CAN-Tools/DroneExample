module DroneExperiment
using SystemSimulator
using SRTExperiments
import SRTExperiments
import SRTLogger, SRTMonitor, SRTCANGateway
import DronePlant as DP
import DroneController as DC

import J1939Parser as CP
include("catalogs.jl")

include("SignalContract.jl")

include("Models.jl")

function simulate(;mode=:mil,duration=8.,dt=0.001,reference=DC.DroneReference(y=1.,z=5.),
                  initial_state=DP.DroneState(),plant=DP.DroneParameters(),
                  controller=DC.DroneControllerParams(m=plant.m,g=plant.g,d=plant.d),
                  timeout=60.,logfile=nothing,monitor_port=0,observe=nothing,clock_policy=:range,can_dt=0.01)
    mode == :vcan && throw(ArgumentError("use independent deployment model and gateway processes for virtual CAN"))
    isfinite(duration) && duration>0 && isfinite(dt) && dt>0 || throw(ArgumentError("time"))
    settings = (;duration,dt,reference,initial_state,plant,controller)
    entry = "using DroneExperiment; DroneExperiment.SRTExperiments.controller_process(DroneExperiment.make_controller)"
    clock = experiment_clock(duration,dt;policy=clock_policy)
    logdir = normpath(joinpath(@__DIR__,"../../logs"))
    run_experiment(REGISTRY,clock,settings,make_plant,make_controller,entry;
                   mode,dt,logdir,state_catalog=STATE_OUTPUT_MESSAGES,
                   command_catalog=THRUST_CMD_MESSAGES,limits=(0.,min(controller.thrust_limit,655.35)),can_dt,
                   timeout,logfile,monitor_port,observe)
end
include("Deployment.jl")
include("DeploymentServices.jl")
end
