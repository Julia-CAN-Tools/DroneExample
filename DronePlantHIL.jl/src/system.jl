struct PlantSlots
    input_T1::Int
    input_T2::Int
    output_y::Int
    output_z::Int
    output_theta::Int
    output_vy::Int
    output_vz::Int
    output_omega::Int
    m::Int
    I::Int
    g::Int
    d::Int
    reset::Int
    y_0::Int
    z_0::Int
    theta_0::Int
    vy_0::Int
    vz_0::Int
    omega_0::Int
    parameter_fault::Int
end

mutable struct DronePlantSystem{I} <: SS.AbstractSystem
    parameter_names::Vector{String}
    initial_values::Dict{String,Float64}
    integrator::I
    integration_dt::Float64
    lifecycle::SS.SystemLifecycle
    lifecycle_slots::Union{SS.LifecycleSlots,Nothing}
    slots::Union{PlantSlots,Nothing}
    parameters::DP.DroneParameters
end

function DronePlantSystem(;
    coordinated::Bool=false,
    parameters::DP.DroneParameters=DP.DroneParameters(),
    integration_dt::Real=0.001,
)
    step = Float64(integration_dt)
    isfinite(step) && step > 0.0 ||
        throw(ArgumentError("integration_dt must be finite and positive"))
    initial_values = Dict{String,Float64}(
        "m" => parameters.m,
        "I" => parameters.I,
        "g" => parameters.g,
        "d" => parameters.d,
        "y_0" => 0.0,
        "z_0" => 0.0,
        "theta_0" => 0.0,
        "vy_0" => 0.0,
        "vz_0" => 0.0,
        "omega_0" => 0.0,
        "reset" => 0.0,
        "parameter_fault" => 0.0,
        "start_cmd" => Float64(!coordinated),
        "stop_cmd" => 0.0,
        "running" => 0.0,
        "elapsed" => 0.0,
        "duration" => 300.0,
    )
    names = [
        "m", "I", "g", "d",
        "y_0", "z_0", "theta_0", "vy_0", "vz_0", "omega_0",
        "reset", "parameter_fault",
        "start_cmd", "stop_cmd", "running", "elapsed", "duration",
    ]
    for key in ["requested_id", "experiment_id", "experiment_state", "ready", "faulted"]
        push!(names, key)
        initial_values[key] = 0.0
    end
    integrator = DP.init_integrator(
        parameters=parameters,
        dt=step,
    )
    return DronePlantSystem(
        names,
        initial_values,
        integrator,
        step,
        SS.SystemLifecycle(; coordinated),
        nothing,
        nothing,
        parameters,
    )
end

SS.parameter_names(system::DronePlantSystem) = copy(system.parameter_names)

function SS.monitor_parameter_names(system::DronePlantSystem)
    readonly = ("experiment_id", "experiment_state", "ready", "faulted", "running", "elapsed", "parameter_fault")
    return String[
        name for name in system.parameter_names if !(name in readonly)
    ]
end

function SS.initialize_parameters!(system::DronePlantSystem, params)
    for name in system.parameter_names
        params[name] = system.initial_values[name]
    end
    return nothing
end

function SS.bind!(system::DronePlantSystem, runtime)
    isapprox(
        round(Int, runtime.dt_seconds / system.integration_dt) *
        system.integration_dt,
        runtime.dt_seconds;
        atol=8eps(runtime.dt_seconds),
        rtol=0.0,
    ) || throw(ArgumentError(
        "SystemSimulator period must be an integer multiple of plant integration_dt",
    ))
    system.lifecycle_slots = SS.bind_experiment!(system.lifecycle, runtime)
    system.slots = PlantSlots(
        SS.signal_slot(runtime.inputs, "can_thrust.T1"),
        SS.signal_slot(runtime.inputs, "can_thrust.T2"),
        SS.signal_slot(runtime.outputs, "can_state.Y"),
        SS.signal_slot(runtime.outputs, "can_state.Z"),
        SS.signal_slot(runtime.outputs, "can_state.Theta"),
        SS.signal_slot(runtime.outputs, "can_state.Vy"),
        SS.signal_slot(runtime.outputs, "can_state.Vz"),
        SS.signal_slot(runtime.outputs, "can_state.Omega"),
        SS.signal_slot(runtime.params, "m"),
        SS.signal_slot(runtime.params, "I"),
        SS.signal_slot(runtime.params, "g"),
        SS.signal_slot(runtime.params, "d"),
        SS.signal_slot(runtime.params, "reset"),
        SS.signal_slot(runtime.params, "y_0"),
        SS.signal_slot(runtime.params, "z_0"),
        SS.signal_slot(runtime.params, "theta_0"),
        SS.signal_slot(runtime.params, "vy_0"),
        SS.signal_slot(runtime.params, "vz_0"),
        SS.signal_slot(runtime.params, "omega_0"),
        SS.signal_slot(runtime.params, "parameter_fault"),
    )
    return nothing
end

function _restore_parameters!(system::DronePlantSystem, params)
    slots = system.slots
    p = system.parameters
    params[slots.m] = p.m
    params[slots.I] = p.I
    params[slots.g] = p.g
    params[slots.d] = p.d
    return nothing
end

function _validated_parameters(system::DronePlantSystem, params)
    slots = system.slots
    values = (
        params[slots.m],
        params[slots.I],
        params[slots.g],
        params[slots.d],
    )
    all(isfinite, values) && all(>(0.0), values) ||
        throw(ArgumentError("m, I, g, and d must be finite and positive"))
    return DP.DroneParameters(
        m=values[1],
        I=values[2],
        g=values[3],
        d=values[4],
    )
end

function SS.valid_monitor_parameters(system::DronePlantSystem, params)
    slots = system.lifecycle_slots
    id = params[slots.requested_id]
    duration = params[slots.duration]
    isinteger(id) && 0 <= id <= maxintfloat() || return false
    isfinite(duration) && duration > 0 || return false
    if system.lifecycle.active && system.lifecycle.coordinated
        id == system.lifecycle.experiment_id && params[slots.reset] == 0 || return false
    end
    try
        _validated_parameters(system, params)
    catch err
        err isa ArgumentError || rethrow()
        return false
    end
    return true
end

function SS.parameters_updated!(system::DronePlantSystem, params)
    slots = system.slots
    try
        system.parameters = _validated_parameters(system, params)
        DP.set_parameters!(system.integrator, system.parameters)
        params[slots.parameter_fault] = 0.0
    catch
        _restore_parameters!(system, params)
        params[slots.parameter_fault] = 1.0
    end
    return nothing
end

function _reset_to_initial_conditions!(system::DronePlantSystem, params)
    slots = system.slots
    state = system.integrator.u
    state.y = params[slots.y_0]
    state.z = params[slots.z_0]
    state.theta = params[slots.theta_0]
    state.vy = params[slots.vy_0]
    state.vz = params[slots.vz_0]
    state.omega = params[slots.omega_0]
    DP.reset!(system.integrator, state; time=0.0)
    return nothing
end

function _publish_state!(system::DronePlantSystem, outputs)
    slots = system.slots
    state = system.integrator.u
    outputs[slots.output_y] = clamp(state.y, -300.0, 355.35)
    outputs[slots.output_z] = clamp(state.z, -300.0, 355.35)
    outputs[slots.output_theta] = clamp(state.theta, -30.0, 35.535)
    outputs[slots.output_vy] = clamp(state.vy, -300.0, 355.35)
    outputs[slots.output_vz] = clamp(state.vz, -300.0, 355.35)
    outputs[slots.output_omega] = clamp(state.omega, -300.0, 355.35)
    return nothing
end

function _finite_state(state)
    return isfinite(state.y) &&
           isfinite(state.z) &&
           isfinite(state.theta) &&
           isfinite(state.vy) &&
           isfinite(state.vz) &&
           isfinite(state.omega)
end

function SS.control_step!(system::DronePlantSystem, inputs, outputs, params, dt)
    slots = system.slots
    event = SS.update_lifecycle!(
        system.lifecycle,
        params,
        system.lifecycle_slots,
        dt,
    )
    event in (:prepared, :started) && _reset_to_initial_conditions!(system, params)
    if params[slots.reset] >= 1.0
        _reset_to_initial_conditions!(system, params)
        params[slots.reset] = 0.0
    end

    if system.lifecycle.active
        T1 = inputs[slots.input_T1]
        T2 = inputs[slots.input_T2]
        safe_T1 = isfinite(T1) ? clamp(T1, 0.0, 655.35) : 0.0
        safe_T2 = isfinite(T2) ? clamp(T2, 0.0, 655.35) : 0.0
        DP.set_thrust!(system.integrator, safe_T1, safe_T2)
        steps = round(Int, dt / system.integration_dt)
        for _ in 1:steps
            DP.step!(system.integrator)
        end
        if !_finite_state(system.integrator.u)
            SS.fault_lifecycle!(system.lifecycle, params, system.lifecycle_slots)
            _reset_to_initial_conditions!(system, params)
        end
    end

    _publish_state!(system, outputs)
    return nothing
end
