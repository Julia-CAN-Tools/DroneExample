# Independent direct-integration oracle for trajectory regression tests.
# Kept in tests only; production simulation uses the signal-bus runtime.
struct SimulationResult
    time::Vector{Float64}
    y::Vector{Float64}
    z::Vector{Float64}
    theta::Vector{Float64}
    vy::Vector{Float64}
    vz::Vector{Float64}
    omega::Vector{Float64}
    T1::Vector{Float64}
    T2::Vector{Float64}
    reference_y::Float64
    reference_z::Float64
end

"""
    simulate(; reference, duration, dt, initial_state, plant, controller)

Run one closed-loop simulation with a constant position reference.
"""
function simulate(;
    reference::DC.DroneReference=DC.DroneReference(y=1.0, z=5.0),
    duration::Real=8.0,
    dt::Real=0.001,
    initial_state=DP.DroneState(),
    plant::DP.DroneParameters=DP.DroneParameters(),
    controller::DC.DroneControllerParams=DC.DroneControllerParams(
        m=plant.m,
        g=plant.g,
        d=plant.d,
    ),
)
    duration > 0 || throw(ArgumentError("duration must be positive"))
    dt > 0 || throw(ArgumentError("dt must be positive"))

    time = collect(0.0:Float64(dt):Float64(duration))
    n = length(time)
    y = Vector{Float64}(undef, n)
    z = similar(y)
    theta = similar(y)
    vy = similar(y)
    vz = similar(y)
    omega = similar(y)
    T1 = similar(y)
    T2 = similar(y)

    command = DC.ThrustCommand()
    integrator = DP.init_integrator(
        state=initial_state,
        parameters=plant,
        tspan=(0.0, duration),
        dt=dt,
    )

    for i in eachindex(time)
        state = integrator.u
        DC.control!(command, state, reference, controller)

        y[i] = state.y
        z[i] = state.z
        theta[i] = state.theta
        vy[i] = state.vy
        vz[i] = state.vz
        omega[i] = state.omega
        T1[i] = command.T1
        T2[i] = command.T2

        if i != n
            DP.set_thrust!(integrator, command)
            DP.step!(integrator)
        end
    end

    return SimulationResult(
        time,
        y,
        z,
        theta,
        vy,
        vz,
        omega,
        T1,
        T2,
        reference.y,
        reference.z,
    )
end
