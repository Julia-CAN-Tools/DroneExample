# Model adapters and deterministic simulation factories.
struct Controller <: AbstractSystem
    command::DC.ThrustCommand
    reference::DC.DroneReference
    params::DC.DroneControllerParams
end
function SystemSimulator.control_step!(c::Controller,x,u,params,dt)
    state = (y=x[1],z=x[2],theta=x[3],vy=x[4],vz=x[5],omega=x[6])
    if length(x) == 8
        c.reference.y,c.reference.z = x[7],x[8]
    end
    DC.control!(c.command,state,c.reference,c.params)
    u[1],u[2] = c.command.T1,c.command.T2
    nothing
end

struct Plant{I} <: AbstractSystem
    integrator::I
end
function SystemSimulator.control_step!(p::Plant,u,x,params,dt)
    DP.set_thrust!(p.integrator,u[1],u[2])
    DP.step!(p.integrator)
    copyto!(x.values,p.integrator.u)
    nothing
end

function make_controller(bus,c;source=:plant_state,age=typemax(UInt64))
    model = Controller(DC.ThrustCommand(),DC.DroneReference(),c.controller)
    rt = SimulationRuntime(model,bus,:controller,(source,:reference),:controller_command,c.dt;max_age_ns=age)
    submit!(rt,Request(bus.session,:controller,1,:start))
    ref = bind_writer(bus,:reference,:scenario)
    values = SignalBuffer(ref)
    values[1],values[2] = c.reference.y,c.reference.z
    function control(k,t)
        require_ok(publish!(ref,values,k,t))
        tick!(rt,k,t)
    end
end

function make_plant(bus,c;source=:controller_command,age=typemax(UInt64))
    integrator = DP.init_integrator(state=c.initial_state,parameters=c.plant,
                                    tspan=(0.,c.duration),dt=c.dt)
    rt = SimulationRuntime(Plant(integrator),bus,:plant,(source,),:plant_state,c.dt;max_age_ns=age)
    submit!(rt,Request(bus.session,:plant,1,:start))
    copyto!(rt.outputs.values,integrator.u)
    require_ok(publish!(rt.writer,rt.outputs,0,0.))
    (k,t,next) -> tick!(rt,k,t;output_step=k+1,output_time=next)
end
