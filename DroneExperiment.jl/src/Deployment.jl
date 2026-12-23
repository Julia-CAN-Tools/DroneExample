# A simulated plant can safely advance with zero actuation when its peer is
# absent or stale. This also bootstraps the two hosts without a step barrier.
# The controller has no fallback and publishes invalid zero when state is lost.
function SystemSimulator.fallback_inputs!(::Plant, inputs)
    fill!(inputs, 0.0)
    true
end

function run_model!(bus,role; stop=()->false, kwargs...)
    runtime = build_model(bus,role;kwargs...)
    require_start = submit!(runtime,Request(bus.session,runtime.target,1,:start))
    require_start == :pending || error("could not start model")
    result = SystemSimulator.run!(runtime;stop)
    runtime.fault && error("model runtime faulted")
    result
end

function build_model(bus,role; dt=0.01, reference=DC.DroneReference(y=1.,z=5.),
                     initial_state=DP.DroneState(), plant=DP.DroneParameters(),
                     controller=DC.DroneControllerParams(m=plant.m,g=plant.g,d=plant.d))
    output,input = role_groups(role)
    dt == 0.01 || throw(ArgumentError("deployment uses the 100 Hz CAN catalog"))
    if role == :plant
        model = Plant(DP.init_integrator(state=initial_state,parameters=plant,dt=dt))
        target = :plant
    else
        model = Controller(DC.ThrustCommand(),DC.DroneReference(y=reference.y,z=reference.z),controller)
        target = :controller
    end
    SimulationRuntime(model,bus,target,(input,),output,dt;max_age_ns=50_000_000)
end
