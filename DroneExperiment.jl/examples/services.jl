# Session ownership and observers need only the shared signal contract.
# Load CAN-specific code only in the gateway process.
module DeploymentServices
using SystemSimulator
import SRTExperiments
include("../src/SignalContract.jl")
if get(ARGS, 1, "") == "gateway"
    import SRTCANGateway
    import J1939Parser as CP
    include("../src/catalogs.jl")
    include("../src/DeploymentServices.jl")
end
end
