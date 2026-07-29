using Test
using DronePlant

@testset "planar drone equations" begin
    parameters = DroneParameters()
    state = DroneState()
    thrust = ThrustInput(
        T1=parameters.m * parameters.g / 2,
        T2=parameters.m * parameters.g / 2,
    )
    model = DroneModel(parameters, thrust)

    rate = derivatives(state, model)
    @test rate.vz ≈ 0.0 atol=1e-14
    @test rate.omega == 0.0

    state.theta = 0.1
    rate = derivatives(state, model)
    @test rate.vy < 0.0
end

@testset "DifferentialEquations integrator" begin
    parameters = DroneParameters()
    thrust = ThrustInput(
        T1=parameters.m * parameters.g / 2,
        T2=parameters.m * parameters.g / 2,
    )
    integrator = init_integrator(thrust=thrust, parameters=parameters)

    for _ in 1:10
        step!(integrator)
    end
    @test integrator.t ≈ 0.01
    @test integrator.u.z ≈ 0.0 atol=1e-12

    thrust.T2 += 0.5
    set_thrust!(integrator, thrust)
    step!(integrator)
    @test integrator.u.omega > 0.0

    reset!(integrator, DroneState(); time=0.0)
    @test integrator.t == 0.0

    step!(integrator)
    @test @allocated(step!(integrator)) == 0
end
