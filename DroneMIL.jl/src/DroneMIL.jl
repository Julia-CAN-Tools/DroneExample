module DroneMIL

import DroneController as DC
import DronePlant as DP

include("simulation.jl")
include("plotting.jl")

export SimulationResult,
       simulate,
       plot_results

end
