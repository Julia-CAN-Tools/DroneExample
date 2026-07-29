module DronePlant

using ComponentArrays: ComponentVector
using OrdinaryDiffEqLowOrderRK: RK4
using SciMLBase: ODEProblem, init, reinit!, step!, u_modified!

include("model.jl")
include("integrator.jl")

export DroneParameters,
       DroneState,
       ThrustInput,
       DroneModel,
       derivatives,
       dynamics!,
       init_integrator,
       set_thrust!,
       set_parameters!,
       reset!,
       step!

end
