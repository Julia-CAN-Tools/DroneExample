module DroneExperiment
using SystemSimulator
import SRTLogger, SRTMonitor, SRTCANGateway
import DronePlant as DP
import DroneController as DC

import J1939Parser as CP
include("catalogs.jl")
include("OfflineCAN.jl")
include("Telemetry.jl")

include("SignalContract.jl")

include("Models.jl")

function simulate(;mode=:mil,duration=8.,dt=0.001,reference=DC.DroneReference(y=1.,z=5.),
                  initial_state=DP.DroneState(),plant=DP.DroneParameters(),
                  controller=DC.DroneControllerParams(m=plant.m,g=plant.g,d=plant.d),
                  timeout=60.,logfile=nothing,monitor_port=0)
    mode == :vcan && throw(ArgumentError("use independent deployment model and gateway processes for virtual CAN"))
    isfinite(duration) && duration>0 && isfinite(dt) && dt>0 || throw(ArgumentError("time"))
    settings = (;duration,dt,reference,initial_state,plant,controller)
    entry = "using DroneExperiment, SystemSimulator; worker(DroneExperiment.make_controller)"
    clock = collect(0.:Float64(dt):Float64(duration))
    logdir = normpath(joinpath(@__DIR__,"../../logs"))
    with_telemetry(REGISTRY,clock,dt,logdir;logfile,monitor_port) do telemetry
        if mode == :offline_can
            return offline_can(REGISTRY,clock,settings,make_plant,make_controller,
                                STATE_OUTPUT_MESSAGES,THRUST_CMD_MESSAGES,(0.,min(controller.thrust_limit,655.35));telemetry)
        end
        lockstep(REGISTRY,clock,settings,
                 make_plant,make_controller,entry;mode,timeout,telemetry)
    end
end
include("Deployment.jl")
include("DeploymentServices.jl")
end
