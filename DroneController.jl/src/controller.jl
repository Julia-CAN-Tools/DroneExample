Base.@kwdef struct DroneControllerParams
    m::Float64 = 1.0
    g::Float64 = 9.81
    d::Float64 = 0.2
    kp_z::Float64 = 5.0
    kd_z::Float64 = 2.0
    kp_y::Float64 = 1.0
    kd_y::Float64 = 1.0
    kp_theta::Float64 = 2.0
    kd_theta::Float64 = 0.5
    thrust_limit::Float64 = 5m * g
end

Base.@kwdef mutable struct DroneMeasurement
    y::Float64 = 0.0
    z::Float64 = 0.0
    theta::Float64 = 0.0
    vy::Float64 = 0.0
    vz::Float64 = 0.0
    omega::Float64 = 0.0
end

Base.@kwdef mutable struct DroneReference
    y::Float64 = 1.0
    z::Float64 = 5.0
end

Base.@kwdef mutable struct ThrustCommand
    T1::Float64 = 0.0
    T2::Float64 = 0.0
end

function zero_thrust!(command::ThrustCommand)
    command.T1 = 0.0
    command.T2 = 0.0
    return command
end

"""
    control!(command, measurement, reference, parameters)

Compute the two rotor thrusts for a planar drone.

The outer loop turns horizontal position error into a desired pitch angle. The
inner loop controls pitch, while a separate PD loop controls altitude.
"""
function control!(
    command::ThrustCommand,
    x,
    reference::DroneReference,
    p::DroneControllerParams=DroneControllerParams(),
)
    if !(isfinite(x.y) && isfinite(x.z) && isfinite(x.theta) &&
         isfinite(x.vy) && isfinite(x.vz) && isfinite(x.omega) &&
         isfinite(reference.y) && isfinite(reference.z))
        return zero_thrust!(command)
    end

    vertical_force = p.m * p.g +
                     p.kp_z * (reference.z - x.z) -
                     p.kd_z * x.vz

    horizontal_acceleration = p.kp_y * (reference.y - x.y) -
                              p.kd_y * x.vy
    desired_theta = clamp(-horizontal_acceleration / p.g, -pi / 4, pi / 4)
    torque = p.kp_theta * (desired_theta - x.theta) -
             p.kd_theta * x.omega

    command.T1 = clamp((vertical_force - torque / p.d) / 2, 0.0, p.thrust_limit)
    command.T2 = clamp((vertical_force + torque / p.d) / 2, 0.0, p.thrust_limit)
    return command
end

function control(
    measurement,
    reference::DroneReference,
    parameters::DroneControllerParams=DroneControllerParams(),
)
    return control!(ThrustCommand(), measurement, reference, parameters)
end
