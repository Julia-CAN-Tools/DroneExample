struct ControllerSlots
    input_y::Int
    input_z::Int
    input_theta::Int
    input_vy::Int
    input_vz::Int
    input_omega::Int
    output_T1::Int
    output_T2::Int
    m::Int
    g::Int
    d::Int
    kp_z::Int
    kd_z::Int
    kp_y::Int
    kd_y::Int
    kp_theta::Int
    kd_theta::Int
    thrust_limit::Int
    y_ref::Int
    z_ref::Int
    parameter_fault::Int
    faulted::Int
end

mutable struct DroneControllerSystem{M,R,C} <: SS.AbstractSystem
    parameter_names::Vector{String}
    initial_values::Dict{String,Float64}
    measurement::M
    reference::R
    command::C
    lifecycle::SS.SystemLifecycle
    lifecycle_slots::Union{SS.LifecycleSlots,Nothing}
    slots::Union{ControllerSlots,Nothing}
    input_sequence::Union{Threads.Atomic{UInt64},Nothing}
    watchdog::SequenceWatchdog
    model_time::Float64
    parameters::DC.DroneControllerParams
end

function DroneControllerSystem(;
    parameters::DC.DroneControllerParams=DC.DroneControllerParams(),
    watchdog_timeout::Real=0.05,
)
    initial_values = Dict{String,Float64}(
        "m" => parameters.m,
        "g" => parameters.g,
        "d" => parameters.d,
        "kp_z" => parameters.kp_z,
        "kd_z" => parameters.kd_z,
        "kp_y" => parameters.kp_y,
        "kd_y" => parameters.kd_y,
        "kp_theta" => parameters.kp_theta,
        "kd_theta" => parameters.kd_theta,
        "thrust_limit" => parameters.thrust_limit,
        "y_ref" => 0.0,
        "z_ref" => 5.0,
        "parameter_fault" => 0.0,
        "faulted" => 0.0,
        "start_cmd" => 1.0,
        "stop_cmd" => 0.0,
        "running" => 0.0,
        "elapsed" => 0.0,
        "duration" => 300.0,
    )
    names = [
        "m", "g", "d",
        "kp_z", "kd_z", "kp_y", "kd_y", "kp_theta", "kd_theta",
        "thrust_limit", "y_ref", "z_ref",
        "parameter_fault", "faulted",
        "start_cmd", "stop_cmd", "running", "elapsed", "duration",
    ]
    return DroneControllerSystem(
        names,
        initial_values,
        DC.DroneMeasurement(),
        DC.DroneReference(y=0.0, z=5.0),
        DC.ThrustCommand(),
        SS.SystemLifecycle(),
        nothing,
        nothing,
        nothing,
        SequenceWatchdog(watchdog_timeout),
        0.0,
        parameters,
    )
end

SS.parameter_names(system::DroneControllerSystem) = copy(system.parameter_names)

function SS.monitor_parameter_names(system::DroneControllerSystem)
    readonly = ("running", "elapsed", "parameter_fault", "faulted")
    return String[
        name for name in system.parameter_names if !(name in readonly)
    ]
end

function SS.initialize_parameters!(system::DroneControllerSystem, params)
    for name in system.parameter_names
        params[name] = system.initial_values[name]
    end
    return nothing
end

function SS.bind!(system::DroneControllerSystem, runtime)
    system.lifecycle_slots = SS.bind_lifecycle(runtime.params)
    system.slots = ControllerSlots(
        SS.signal_slot(runtime.inputs, "can_state.Y"),
        SS.signal_slot(runtime.inputs, "can_state.Z"),
        SS.signal_slot(runtime.inputs, "can_state.Theta"),
        SS.signal_slot(runtime.inputs, "can_state.Vy"),
        SS.signal_slot(runtime.inputs, "can_state.Vz"),
        SS.signal_slot(runtime.inputs, "can_state.Omega"),
        SS.signal_slot(runtime.outputs, "can_thrust.T1"),
        SS.signal_slot(runtime.outputs, "can_thrust.T2"),
        SS.signal_slot(runtime.params, "m"),
        SS.signal_slot(runtime.params, "g"),
        SS.signal_slot(runtime.params, "d"),
        SS.signal_slot(runtime.params, "kp_z"),
        SS.signal_slot(runtime.params, "kd_z"),
        SS.signal_slot(runtime.params, "kp_y"),
        SS.signal_slot(runtime.params, "kd_y"),
        SS.signal_slot(runtime.params, "kp_theta"),
        SS.signal_slot(runtime.params, "kd_theta"),
        SS.signal_slot(runtime.params, "thrust_limit"),
        SS.signal_slot(runtime.params, "y_ref"),
        SS.signal_slot(runtime.params, "z_ref"),
        SS.signal_slot(runtime.params, "parameter_fault"),
        SS.signal_slot(runtime.params, "faulted"),
    )
    index = findfirst(
        state -> state.config.name == :can_state,
        runtime.io_states,
    )
    index === nothing &&
        throw(ArgumentError("controller requires :can_state input"))
    system.input_sequence = runtime.io_states[index].input_seq
    return nothing
end

function _restore_parameters!(system::DroneControllerSystem, params)
    slots = system.slots
    p = system.parameters
    params[slots.m] = p.m
    params[slots.g] = p.g
    params[slots.d] = p.d
    params[slots.kp_z] = p.kp_z
    params[slots.kd_z] = p.kd_z
    params[slots.kp_y] = p.kp_y
    params[slots.kd_y] = p.kd_y
    params[slots.kp_theta] = p.kp_theta
    params[slots.kd_theta] = p.kd_theta
    params[slots.thrust_limit] = p.thrust_limit
    return nothing
end

function _validated_parameters(system::DroneControllerSystem, params)
    slots = system.slots
    physical = (params[slots.m], params[slots.g], params[slots.d])
    gains = (
        params[slots.kp_z],
        params[slots.kd_z],
        params[slots.kp_y],
        params[slots.kd_y],
        params[slots.kp_theta],
        params[slots.kd_theta],
    )
    limit = params[slots.thrust_limit]
    all(isfinite, physical) && all(>(0.0), physical) ||
        throw(ArgumentError("m, g, and d must be finite and positive"))
    all(isfinite, gains) && all(>=(0.0), gains) ||
        throw(ArgumentError("controller gains must be finite and nonnegative"))
    isfinite(limit) && limit > 0.0 ||
        throw(ArgumentError("thrust_limit must be finite and positive"))
    return DC.DroneControllerParams(
        m=physical[1],
        g=physical[2],
        d=physical[3],
        kp_z=gains[1],
        kd_z=gains[2],
        kp_y=gains[3],
        kd_y=gains[4],
        kp_theta=gains[5],
        kd_theta=gains[6],
        thrust_limit=limit,
    )
end

function SS.parameters_updated!(system::DroneControllerSystem, params)
    slots = system.slots
    try
        system.parameters = _validated_parameters(system, params)
        params[slots.parameter_fault] = 0.0
    catch
        _restore_parameters!(system, params)
        params[slots.parameter_fault] = 1.0
    end
    return nothing
end

function prepare_safe_output!(system::DroneControllerSystem, outputs)
    DC.zero_thrust!(system.command)
    slots = system.slots
    outputs[slots.output_T1] = 0.0
    outputs[slots.output_T2] = 0.0
    return nothing
end

function _copy_measurement!(system::DroneControllerSystem, inputs)
    slots = system.slots
    measurement = system.measurement
    measurement.y = inputs[slots.input_y]
    measurement.z = inputs[slots.input_z]
    measurement.theta = inputs[slots.input_theta]
    measurement.vy = inputs[slots.input_vy]
    measurement.vz = inputs[slots.input_vz]
    measurement.omega = inputs[slots.input_omega]
    return nothing
end

function _finite_measurement(measurement)
    return isfinite(measurement.y) &&
           isfinite(measurement.z) &&
           isfinite(measurement.theta) &&
           isfinite(measurement.vy) &&
           isfinite(measurement.vz) &&
           isfinite(measurement.omega)
end

function SS.control_step!(system::DroneControllerSystem, inputs, outputs, params, dt)
    slots = system.slots
    if !isfinite(dt) || dt <= 0.0
        params[slots.faulted] = 1.0
        prepare_safe_output!(system, outputs)
        return nothing
    end

    SS.update_lifecycle!(
        system.lifecycle,
        params,
        system.lifecycle_slots,
        dt,
    )
    system.model_time += dt
    sequence = system.input_sequence === nothing ?
               UInt64(0) : system.input_sequence[]
    observe!(system.watchdog, sequence, system.model_time)

    if !system.lifecycle.active ||
       !is_fresh(system.watchdog, system.model_time) ||
       params[slots.faulted] >= 1.0
        prepare_safe_output!(system, outputs)
        return nothing
    end

    _copy_measurement!(system, inputs)
    system.reference.y = params[slots.y_ref]
    system.reference.z = params[slots.z_ref]
    if !_finite_measurement(system.measurement) ||
       !isfinite(system.reference.y) ||
       !isfinite(system.reference.z)
        prepare_safe_output!(system, outputs)
        return nothing
    end

    DC.control!(
        system.command,
        system.measurement,
        system.reference,
        system.parameters,
    )
    outputs[slots.output_T1] = system.command.T1
    outputs[slots.output_T2] = system.command.T2
    return nothing
end
