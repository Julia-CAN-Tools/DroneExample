# A simulated plant can safely advance with zero actuation when its peer is
# absent or stale. This also bootstraps the two hosts without a step barrier.
# The controller has no fallback and publishes invalid zero when state is lost.
function SystemSimulator.fallback_inputs!(::Plant, inputs)
    fill!(inputs, 0.0)
    true
end

run_model!(bus,role;kwargs...) = SRTExperiments.run_model!(build_model,bus,role;kwargs...)

function build_model(bus,role; dt=0.01, can_dt=0.01, reference=DC.DroneReference(y=1.,z=5.),
                     initial_state=DP.DroneState(), plant=DP.DroneParameters(),
                     controller=DC.DroneControllerParams(m=plant.m,g=plant.g,d=plant.d))
    output,input = role_groups(role)
    dt == can_dt || throw(ArgumentError("deployment timestep must match can_dt"))
    settings = (;initial_state,plant,dt,reference,controller)
    model = role == :plant ? make_plant(settings) : make_controller(settings)
    target = only(g.owner for g in REGISTRY.groups if g.name == output)
    SimulationRuntime(model,bus,target,(input,),output,dt;max_age_ns=50_000_000)
end
