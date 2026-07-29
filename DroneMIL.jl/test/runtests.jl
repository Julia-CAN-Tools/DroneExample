using Test
using DroneController
using DroneMIL
using DronePlant

@testset "constant-reference simulation" begin
    reference = DroneReference(y=1.0, z=5.0)
    result = simulate(reference=reference, duration=2.0)

    @test result.time[1] == 0.0
    @test result.time[end] == 2.0
    @test all(isfinite, result.y)
    @test all(isfinite, result.z)
    @test all(>=(0.0), result.T1)
    @test all(>=(0.0), result.T2)
    @test abs(result.z[end] - reference.z) < abs(result.z[1] - reference.z)

    mktempdir() do directory
        path = joinpath(directory, "response.svg")
        figure = plot_results(
            result;
            filename=path,
        )
        @test isfile(path)
        @test figure !== nothing
        @test occursin("<svg", read(path, String))
    end
end
