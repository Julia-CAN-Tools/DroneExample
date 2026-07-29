using Test
using DroneController

@testset "planar drone controller" begin
    parameters = DroneControllerParams()
    measurement = DroneMeasurement()
    reference = DroneReference()
    command = ThrustCommand()

    control!(command, measurement, reference, parameters)
    @test 0.0 <= command.T1 <= parameters.thrust_limit
    @test 0.0 <= command.T2 <= parameters.thrust_limit
    @test command.T1 != command.T2

    reference.y = 0.0
    reference.z = 0.0
    control!(command, measurement, reference, parameters)
    @test command.T1 ≈ parameters.m * parameters.g / 2
    @test command.T2 ≈ parameters.m * parameters.g / 2

    measurement.z = NaN
    control!(command, measurement, reference, parameters)
    @test command.T1 == 0.0
    @test command.T2 == 0.0

    measurement.z = 0.0
    control!(command, measurement, reference, parameters)
    @test @allocated(control!(
        command, measurement, reference, parameters,
    )) == 0
end
