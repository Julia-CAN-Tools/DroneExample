mutable struct SequenceWatchdog
    timeout::Float64
    last_sequence::UInt64
    last_observation_time::Float64
    seen::Bool

    function SequenceWatchdog(timeout::Real)
        value = Float64(timeout)
        isfinite(value) && value > 0.0 ||
            throw(ArgumentError("watchdog timeout must be finite and positive"))
        return new(value, UInt64(0), 0.0, false)
    end
end

function observe!(watchdog::SequenceWatchdog, sequence::UInt64, time::Float64)
    if !watchdog.seen
        if sequence != UInt64(0)
            watchdog.seen = true
            watchdog.last_sequence = sequence
            watchdog.last_observation_time = time
        end
    elseif sequence != watchdog.last_sequence
        watchdog.last_sequence = sequence
        watchdog.last_observation_time = time
    end
    return nothing
end

is_fresh(watchdog::SequenceWatchdog, time::Float64) =
    watchdog.seen &&
    time - watchdog.last_observation_time <= watchdog.timeout

function reset!(watchdog::SequenceWatchdog)
    watchdog.last_sequence = UInt64(0)
    watchdog.last_observation_time = 0.0
    watchdog.seen = false
    return watchdog
end
