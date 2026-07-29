Base.@kwdef struct DroneParameters
    m::Float64 = 1.0
    I::Float64 = 0.01
    g::Float64 = 9.81
    d::Float64 = 0.2
end

DroneState(;
    y=0.0,
    z=0.0,
    theta=0.0,
    vy=0.0,
    vz=0.0,
    omega=0.0,
) = ComponentVector(
    y=Float64(y),
    z=Float64(z),
    theta=Float64(theta),
    vy=Float64(vy),
    vz=Float64(vz),
    omega=Float64(omega),
)

Base.@kwdef mutable struct ThrustInput
    T1::Float64 = 0.0
    T2::Float64 = 0.0
end

mutable struct DroneModel
    parameters::DroneParameters
    thrust::ThrustInput
end

DroneModel(;
    parameters::DroneParameters=DroneParameters(),
    thrust::ThrustInput=ThrustInput(),
) = DroneModel(parameters, thrust)

"""
    derivatives(state, model)

Planar rigid-body equations in SI units. The state is
`(y, z, theta, vy, vz, omega)`.
"""
function derivatives(x, model::DroneModel)
    p = model.parameters
    thrust = model.thrust
    total_thrust = thrust.T1 + thrust.T2
    return (
        y=x.vy,
        z=x.vz,
        theta=x.omega,
        vy=-total_thrust * sin(x.theta) / p.m,
        vz=total_thrust * cos(x.theta) / p.m - p.g,
        omega=(thrust.T2 - thrust.T1) * p.d / p.I,
    )
end

function dynamics!(dx, x, model::DroneModel, _time)
    rate = derivatives(x, model)
    dx.y = rate.y
    dx.z = rate.z
    dx.theta = rate.theta
    dx.vy = rate.vy
    dx.vz = rate.vz
    dx.omega = rate.omega
    return nothing
end
