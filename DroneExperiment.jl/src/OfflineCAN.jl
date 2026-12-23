# This finite, deterministic experiment is a codec regression test. Its
# coordinator advances the models in a known order and uses in-memory frames.
# Live HIL uses the independent processes in Deployment.jl instead.
function offline_can(registry, clock, settings, make_plant, make_controller,
                     state_frames, command_frames, limits; telemetry=nothing)
    settings.dt == 0.01 || throw(ArgumentError("offline CAN requires a 10 ms step"))
    bus = LocalSignalBus(SRTCANGateway.virtual_registry(registry))
    try
        states = SRTCANGateway.Route(bus, :plant_state, state_frames,
                                     SRTCANGateway.Loopback(); max_age_ns=typemax(UInt64))
        commands = SRTCANGateway.Route(bus, :controller_command, command_frames,
                                       SRTCANGateway.Loopback(); limits, max_age_ns=typemax(UInt64))
        try
            controller = make_controller(bus, settings; source=:plant_state_rx)
            plant = make_plant(bus, settings; source=:controller_command_rx)
            nx, nu = length(states.decoded), length(commands.decoded)
            samples = Matrix{Float64}(undef, nx + nu, length(clock))
            for i in eachindex(clock)
                k = i - 1
                require_ok(SRTCANGateway.transfer!(states; enabled=true))
                require_ok(controller(k, clock[i]))
                require_ok(SRTCANGateway.transfer!(commands; enabled=true))
                telemetry === nothing || telemetry(k, clock[i], states.decoded, commands.decoded)
                copyto!(samples, k*(nx+nu)+1, states.decoded.values, 1, nx)
                copyto!(samples, k*(nx+nu)+nx+1, commands.decoded.values, 1, nu)
                i == lastindex(clock) || require_ok(plant(k, clock[i], clock[i+1]))
            end
            (; time=clock, samples, worst_lateness_ns=UInt64(0))
        finally
            require_ok(SRTCANGateway.zero!(commands))
        end
    finally
        close!(bus)
    end
end
