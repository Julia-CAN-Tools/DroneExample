"""
    init_integrator(; state, thrust, parameters, tspan, dt)

Create a fixed-step RK4 integrator using the standard DifferentialEquations
`ODEProblem`/`init` interface.
"""
function init_integrator(;
    state=DroneState(),
    thrust::ThrustInput=ThrustInput(),
    parameters::DroneParameters=DroneParameters(),
    tspan::Tuple{<:Real,<:Real}=(0.0, Inf),
    dt::Real=0.001,
)
    model = DroneModel(
        parameters,
        ThrustInput(T1=thrust.T1, T2=thrust.T2),
    )
    problem = ODEProblem(
        dynamics!,
        copy(state),
        (Float64(tspan[1]), Float64(tspan[2])),
        model,
    )
    return init(
        problem,
        RK4();
        dt=Float64(dt),
        adaptive=false,
        save_everystep=false,
    )
end

function set_thrust!(integrator, thrust)
    return set_thrust!(integrator, thrust.T1, thrust.T2)
end

function set_thrust!(integrator, T1::Real, T2::Real)
    integrator.p.thrust.T1 = Float64(T1)
    integrator.p.thrust.T2 = Float64(T2)
    u_modified!(integrator, true)
    return integrator
end

function set_parameters!(integrator, parameters::DroneParameters)
    integrator.p.parameters = parameters
    u_modified!(integrator, true)
    return integrator
end

function reset!(integrator, state; time::Real=integrator.t)
    reinit!(integrator, state; t0=Float64(time), erase_sol=true)
    return integrator
end
