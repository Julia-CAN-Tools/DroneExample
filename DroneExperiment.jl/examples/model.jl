# The model process loads only the model adapters and the bus/runtime.
module DeploymentModel
using SystemSimulator
import SRTExperiments
import DronePlant as DP
import DroneController as DC
include("../src/SignalContract.jl")
include("../src/Models.jl")
include("../src/Deployment.jl")
end
